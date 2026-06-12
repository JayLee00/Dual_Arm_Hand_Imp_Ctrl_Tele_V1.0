#include "Ethercat_setting.h"

#include <sys/time.h>
#include <algorithm>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <limits>
#include <pthread.h>
#include <unistd.h>

#include "ethercat.h"

#include "fk_solver.h"
#include "shm.h"

// Global shutdown flag — declared extern in Ethercat_setting.h so that
// franka_arm.cpp and shm_print.cpp can read it without circular includes.
volatile std::sig_atomic_t g_request_shutdown = 0;

namespace
{
constexpr int64_t NSEC_PER_SEC = 1000000000;
constexpr int EC_TIMEOUTMON = 500;
constexpr float kPiF = 3.14159265358979323846f;
constexpr float kHandTickToRad = kPiF / 8192.0f;
constexpr float kHandRadToTick = 8192.0f / kPiF;

typedef union
{
    uint8_t Byte[256];
    struct
    {
        uint16_t Hand_status1;
        uint16_t Hand_status2;

        int16_t Position[16];
        int16_t Current[16];
        int16_t Kinesthetic[12];
        int16_t Tactile[60];
        int16_t ADD_INFO[22];
    } OUT;
} Robot_Hand_Data;

typedef union
{
    uint8_t Byte[64];
    struct
    {
        uint16_t Hand_status1;
        uint16_t Hand_status2;

        int16_t JOINT_TARGET[16];
        int16_t ADD_INFO[14];
    } IN;
} Robot_Hand_Command;

struct EthercatMasterRuntime
{
    EthercatMasterConfig cfg{};

    ecx_contextt context{};
    ecx_portt port{};
    int slavecount = 0;
    ec_slavet slavelist[EC_MAXSLAVE]{};
    ec_groupt grouplist[EC_MAXGROUP]{};
    uint8 esibuf[EC_MAXEEPBUF]{};
    uint32 esimap[EC_MAXEEPBITMAP]{};
    ec_eringt elist{};
    ec_idxstackT idxstack{};
    boolean ecaterror = FALSE;
    int64 dc_time = 0;
    ec_SMcommtypet sm_commtype[EC_MAX_MAPT]{};
    ec_PDOassignt pdo_assign[EC_MAX_MAPT]{};
    ec_PDOdesct pdo_desc[EC_MAX_MAPT]{};
    ec_eepromSMt eep_sm{};
    ec_eepromFMMUt eep_fmmu{};
    char io_map[4096]{};

    Robot_Hand_Data rx{};
    Robot_Hand_Command tx{};

    uint8* digout = nullptr;
    int expected_wkc = 0;
    volatile int wkc = 0;
    uint8 current_group = 0;
    int64 toff = 0;
    bool running = false;
    bool hand_targets_synced = false;
    bool cyclic_thread_started = false;
    bool check_thread_started = false;
    pthread_t cyclic_thread{};
    pthread_t check_thread{};
};

SHMmsgs* g_shm_msgs = nullptr;
int g_shm_id = -1;
// g_request_shutdown is defined at file scope above the anonymous namespace.

void add_timespec(struct timespec* ts, int64 addtime)
{
    int64 sec;
    int64 nsec;

    nsec = addtime % NSEC_PER_SEC;
    sec = (addtime - nsec) / NSEC_PER_SEC;
    ts->tv_sec += sec;
    ts->tv_nsec += nsec;
    if (ts->tv_nsec > NSEC_PER_SEC)
    {
        nsec = ts->tv_nsec % NSEC_PER_SEC;
        ts->tv_sec += (ts->tv_nsec - nsec) / NSEC_PER_SEC;
        ts->tv_nsec = nsec;
    }
}

void ec_sync(int64 reftime, int64 cycletime, int64* offsettime)
{
    static thread_local int64 integral = 0;
    int64 delta = (reftime - 50000) % cycletime;

    if (delta > (cycletime / 2))
    {
        delta -= cycletime;
    }
    if (delta > 0)
    {
        integral++;
    }
    if (delta < 0)
    {
        integral--;
    }

    *offsettime = -(delta / 100) - (integral / 20);
}

int16_t rad_to_hand_tick(float rad)
{
    const float tick_f = rad * kHandRadToTick;
    const long tick_rounded = std::lround(tick_f);
    const long tick_clamped = std::clamp(
        tick_rounded,
        static_cast<long>(std::numeric_limits<int16_t>::min()),
        static_cast<long>(std::numeric_limits<int16_t>::max()));
    return static_cast<int16_t>(tick_clamped);
}

void init_master_context(EthercatMasterRuntime* master)
{
    master->context.port = &master->port;
    master->context.slavelist = &master->slavelist[0];
    master->context.slavecount = &master->slavecount;
    master->context.maxslave = EC_MAXSLAVE;
    master->context.grouplist = &master->grouplist[0];
    master->context.maxgroup = EC_MAXGROUP;
    master->context.esibuf = &master->esibuf[0];
    master->context.esimap = &master->esimap[0];
    master->context.esislave = 0;
    master->context.elist = &master->elist;
    master->context.idxstack = &master->idxstack;
    master->context.ecaterror = &master->ecaterror;
    master->context.DCtime = &master->dc_time;
    master->context.SMcommtype = &master->sm_commtype[0];
    master->context.PDOassign = &master->pdo_assign[0];
    master->context.PDOdesc = &master->pdo_desc[0];
    master->context.eepSM = &master->eep_sm;
    master->context.eepFMMU = &master->eep_fmmu;
    master->context.FOEhook = nullptr;
    master->context.EOEhook = nullptr;
    master->context.manualstatechange = 0;
    master->context.userdata = master;
}

void print_master_state_error(EthercatMasterRuntime* master)
{
    ecx_readstate(&master->context);
    for (int slave = 1; slave <= master->slavecount; ++slave)
    {
        if (master->slavelist[slave].state != EC_STATE_OPERATIONAL)
        {
            std::printf("[%s] Slave %d State=0x%2.2x StatusCode=0x%4.4x : %s\n",
                        master->cfg.label,
                        slave,
                        master->slavelist[slave].state,
                        master->slavelist[slave].ALstatuscode,
                        ec_ALstatuscode2string(master->slavelist[slave].ALstatuscode));
        }
    }
}

void* ecatthread(void* ptr)
{
    auto* master = static_cast<EthercatMasterRuntime*>(ptr);
    const int hand = master->cfg.hand_index;

    struct timespec ts, tleft;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    const int ht = (ts.tv_nsec / 1000000) + 1;
    ts.tv_nsec = ht * 1000000;

    const int64 cycletime = static_cast<int64>(master->cfg.cycle_us) * 1000;
    master->toff = 0;

    ecx_send_processdata(&master->context);
    while (master->running && !g_request_shutdown)
    {
        add_timespec(&ts, cycletime + master->toff);
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, &tleft);

        master->wkc = ecx_receive_processdata(&master->context, EC_TIMEOUTRET);

        if (g_shm_msgs != nullptr)
        {
            if (master->slavelist[0].inputs != nullptr)
            {
                for (int i = 0; i < Hand_Data_Read_Byte_Num; ++i)
                {
                    master->rx.Byte[i] = master->slavelist[0].inputs[i];
                }
            }

            for (int i = 0; i < Hand_DOF; ++i)
            {
                g_shm_msgs->Hand_q_pos[hand][i] =
                    static_cast<float>(master->rx.OUT.Position[i]) * kHandTickToRad;
                g_shm_msgs->Hand_q_cur[hand][i] = static_cast<float>(master->rx.OUT.Current[i]);
            }

            if (!master->hand_targets_synced)
            {
                sync_hand_targets_from_position(g_shm_msgs, hand);
                master->hand_targets_synced = true;
                std::printf("[%s] Hand_q_tar synced from current Hand_q_pos.\n", master->cfg.label);
            }

            master->tx.IN.Hand_status1 = (g_shm_msgs->Hand_servo_on[hand] == 1) ? 0xFFFF : 0x0000;
            master->tx.IN.Hand_status2 = g_shm_msgs->Hand_mode[hand];

            for (int i = 0; i < Hand_DOF; ++i)
            {
                master->tx.IN.JOINT_TARGET[i] = rad_to_hand_tick(g_shm_msgs->Hand_q_tar[hand][i]);
            }

            if (master->slavelist[0].outputs != nullptr)
            {
                for (int i = 0; i < Hand_Data_Write_Byte_Num; ++i)
                {
                    master->slavelist[0].outputs[i] = master->tx.Byte[i];
                }
            }
            for (int i = 0; i < Kinesthetic_Sensor_Num; ++i)
            {
                for (int j = 0; j < Kinesthetic_Sensor_DOF; ++j)
                {
                    g_shm_msgs->Hand_kin[hand][i][j] =
                        static_cast<float>(master->rx.OUT.Kinesthetic[3 * i + j]);
                }
            }
            for (int i = 0; i < Tactile_Sensor_Num; ++i)
            {
                g_shm_msgs->Hand_tac[hand][i] = static_cast<float>(master->rx.OUT.Tactile[i]);
            }

            compute_hand_fk_from_joint_pos(
                g_shm_msgs->Hand_q_pos[hand], g_shm_msgs->Hand_c_pos[hand], g_shm_msgs->Hand_c_quat[hand]);
        }

        if (master->digout != nullptr)
        {
            *master->digout = static_cast<uint8>((master->wkc / 16) & 0xff);
        }

        if (master->slavelist[0].hasdc)
        {
            ec_sync(master->dc_time, cycletime, &master->toff);
        }
        ecx_send_processdata(&master->context);
    }

    return nullptr;
}

void* ecatcheck(void* ptr)
{
    auto* master = static_cast<EthercatMasterRuntime*>(ptr);

    while (master->running && !g_request_shutdown)
    {
        if ((master->wkc < master->expected_wkc) || master->grouplist[master->current_group].docheckstate)
        {
            if (master->grouplist[master->current_group].docheckstate)
            {
                std::printf("[%s] checking slave states\n", master->cfg.label);
            }

            master->grouplist[master->current_group].docheckstate = FALSE;
            ecx_readstate(&master->context);

            for (int slave = 1; slave <= master->slavecount; ++slave)
            {
                if ((master->slavelist[slave].group == master->current_group) &&
                    (master->slavelist[slave].state != EC_STATE_OPERATIONAL))
                {
                    master->grouplist[master->current_group].docheckstate = TRUE;
                    if (master->slavelist[slave].state == (EC_STATE_SAFE_OP + EC_STATE_ERROR))
                    {
                        std::printf("[%s] ERROR : slave %d is in SAFE_OP + ERROR, attempting ack.\n",
                                    master->cfg.label, slave);
                        master->slavelist[slave].state = (EC_STATE_SAFE_OP + EC_STATE_ACK);
                        ecx_writestate(&master->context, static_cast<uint16>(slave));
                    }
                    else if (master->slavelist[slave].state == EC_STATE_SAFE_OP)
                    {
                        std::printf("[%s] WARNING : slave %d is in SAFE_OP, change to OPERATIONAL.\n",
                                    master->cfg.label, slave);
                        master->slavelist[slave].state = EC_STATE_OPERATIONAL;
                        ecx_writestate(&master->context, static_cast<uint16>(slave));
                    }
                    else if (master->slavelist[slave].state > EC_STATE_NONE)
                    {
                        if (ecx_reconfig_slave(&master->context, static_cast<uint16>(slave), EC_TIMEOUTMON))
                        {
                            master->slavelist[slave].islost = FALSE;
                            std::printf("[%s] MESSAGE : slave %d reconfigured\n", master->cfg.label, slave);
                        }
                    }
                    else if (!master->slavelist[slave].islost)
                    {
                        ecx_statecheck(&master->context, static_cast<uint16>(slave), EC_STATE_OPERATIONAL, EC_TIMEOUTRET);
                        if (master->slavelist[slave].state == EC_STATE_NONE)
                        {
                            master->slavelist[slave].islost = TRUE;
                            std::printf("[%s] ERROR : slave %d lost\n", master->cfg.label, slave);
                        }
                    }
                }

                if (master->slavelist[slave].islost)
                {
                    if (master->slavelist[slave].state == EC_STATE_NONE)
                    {
                        if (ecx_recover_slave(&master->context, static_cast<uint16>(slave), EC_TIMEOUTMON))
                        {
                            master->slavelist[slave].islost = FALSE;
                            std::printf("[%s] MESSAGE : slave %d recovered\n", master->cfg.label, slave);
                        }
                    }
                    else
                    {
                        master->slavelist[slave].islost = FALSE;
                        std::printf("[%s] MESSAGE : slave %d found\n", master->cfg.label, slave);
                    }
                }
            }

            if (!master->grouplist[master->current_group].docheckstate)
            {
                std::printf("[%s] OK : all slaves resumed OPERATIONAL.\n", master->cfg.label);
            }
        }
        osal_usleep(10000);
    }

    return nullptr;
}

bool ethercat_start_master(EthercatMasterRuntime* master)
{
    if (master->cfg.if_name == nullptr || master->cfg.if_name[0] == '\0')
    {
        std::printf("[%s] invalid interface name\n", master->cfg.label);
        return false;
    }

    init_master_context(master);

    if (!ecx_init(&master->context, master->cfg.if_name))
    {
        std::printf("[%s] No socket connection on %s\nExecute as root\n",
                    master->cfg.label, master->cfg.if_name);
        return false;
    }

    std::printf("[%s] ec_init on %s succeeded.\n", master->cfg.label, master->cfg.if_name);

    if (ecx_config_init(&master->context, FALSE) <= 0)
    {
        std::printf("[%s] No slaves found!\n", master->cfg.label);
        ecx_close(&master->context);
        return false;
    }

    ecx_config_map_group(&master->context, master->io_map, master->current_group);
    ecx_configdc(&master->context);
    std::printf("[%s] %d slaves found and configured.\n", master->cfg.label, master->slavecount);

    ecx_statecheck(&master->context, 0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE);
    ecx_readstate(&master->context);

    for (int cnt = 1; cnt <= master->slavecount; ++cnt)
    {
        std::printf("[%s] Slave:%d Name:%s Output size:%3d bits Input size:%3d bits State:%2d delay:%d hasdc:%d\r\n",
                    master->cfg.label,
                    cnt,
                    master->slavelist[cnt].name,
                    master->slavelist[cnt].Obits,
                    master->slavelist[cnt].Ibits,
                    master->slavelist[cnt].state,
                    static_cast<int>(master->slavelist[cnt].pdelay),
                    master->slavelist[cnt].hasdc);

        if ((master->digout == nullptr) &&
            ((master->slavelist[cnt].eep_id == 0x0af83052) || (master->slavelist[cnt].eep_id == 0x07d83052)))
        {
            master->digout = master->slavelist[cnt].outputs;
        }
    }

    const int max_hands_by_output =
        (Hand_Data_Write_Byte_Num > 0) ? (static_cast<int>(master->slavelist[0].Obytes) / Hand_Data_Write_Byte_Num) : 0;
    const int max_hands_by_input =
        (Hand_Data_Read_Byte_Num > 0) ? (static_cast<int>(master->slavelist[0].Ibytes) / Hand_Data_Read_Byte_Num) : 0;
    const int max_hands_by_pdo = std::min(max_hands_by_output, max_hands_by_input);
    if (max_hands_by_pdo < 1)
    {
        std::printf("[%s] ERROR : PDO layout does not support one hand (Obytes=%u, Ibytes=%u)\n",
                    master->cfg.label, master->slavelist[0].Obytes, master->slavelist[0].Ibytes);
        ecx_close(&master->context);
        return false;
    }

    master->expected_wkc =
        (master->grouplist[master->current_group].outputsWKC * 2) +
        master->grouplist[master->current_group].inputsWKC;
    std::printf("[%s] Calculated workcounter %d\n", master->cfg.label, master->expected_wkc);

    ecx_send_processdata(&master->context);
    ecx_receive_processdata(&master->context, EC_TIMEOUTRET);

    std::printf("[%s] Request operational state for all slaves\n", master->cfg.label);
    master->slavelist[0].state = EC_STATE_OPERATIONAL;
    ecx_writestate(&master->context, 0);

    ecx_statecheck(&master->context, 0, EC_STATE_OPERATIONAL, 5 * EC_TIMEOUTSTATE);
    if (master->slavelist[0].state != EC_STATE_OPERATIONAL)
    {
        std::printf("[%s] Not all slaves reached operational state.\n", master->cfg.label);
        print_master_state_error(master);
        ecx_close(&master->context);
        return false;
    }

    std::printf("[%s] Operational state reached.\n", master->cfg.label);

    master->running = true;
    if (pthread_create(&master->cyclic_thread, nullptr, &ecatthread, master) == 0)
    {
        master->cyclic_thread_started = true;
    }
    else
    {
        std::printf("[%s] Failed to create cyclic thread.\n", master->cfg.label);
        master->running = false;
        ecx_close(&master->context);
        return false;
    }

    if (pthread_create(&master->check_thread, nullptr, &ecatcheck, master) == 0)
    {
        master->check_thread_started = true;
    }
    else
    {
        std::printf("[%s] Failed to create check thread.\n", master->cfg.label);
        master->running = false;
        if (master->cyclic_thread_started)
        {
            pthread_join(master->cyclic_thread, nullptr);
            master->cyclic_thread_started = false;
        }
        ecx_close(&master->context);
        return false;
    }

    return true;
}

void ethercat_stop_master(EthercatMasterRuntime* master)
{
    master->running = false;

    if (master->cyclic_thread_started)
    {
        pthread_join(master->cyclic_thread, nullptr);
        master->cyclic_thread_started = false;
    }
    if (master->check_thread_started)
    {
        pthread_join(master->check_thread, nullptr);
        master->check_thread_started = false;
    }

    if (master->slavecount > 0)
    {
        std::printf("[%s] Request safe operational state for all slaves\n", master->cfg.label);
        master->slavelist[0].state = EC_STATE_SAFE_OP;
        ecx_writestate(&master->context, 0);
    }
    ecx_close(&master->context);
}
} // namespace

void signal_callback_handler(int signum)
{
    (void)signum;
    // Ctrl+C → 즉시 강제 종료.
    // _Exit()는 atexit/소멸자 없이 바로 프로세스를 종료한다.
    // 터미널이 raw 모드인 경우 Ctrl+C는 입력 스레드(0x03)가 처리하므로
    // 여기는 외부 kill -INT 등에 대한 백업 경로.
    _Exit(0);
}

void ethercat_run(const char* hand0_if_name, const char* hand1_if_name)
{
    g_request_shutdown = 0;

    init_shm(shm_msg_key, g_shm_id, &g_shm_msgs);

    EthercatMasterRuntime masters[Hand_Num]{};
    masters[0].cfg = {
        (hand0_if_name != nullptr && hand0_if_name[0] != '\0') ? hand0_if_name : kDefaultHand0IfName,
        0,
        kEthercatDefaultCycleUs,
        "hand0"};
    masters[1].cfg = {
        (hand1_if_name != nullptr && hand1_if_name[0] != '\0') ? hand1_if_name : kDefaultHand1IfName,
        1,
        kEthercatDefaultCycleUs,
        "hand1"};

    int started_count = 0;
    for (int i = 0; i < Hand_Num; ++i)
    {
        if (!ethercat_start_master(&masters[i]))
        {
            g_request_shutdown = 1;
            for (int j = 0; j < started_count; ++j)
            {
                ethercat_stop_master(&masters[j]);
            }
            deleteSharedMemory(g_shm_id, g_shm_msgs);
            return;
        }
        started_count++;
    }

    std::printf("EtherCAT operation started on %d ports (Ctrl+C to stop)\n", started_count);
    std::fflush(stdout);
    while (!g_request_shutdown)
    {
        osal_usleep(20000);
    }

    std::printf("\nExiting: interrupt received (Ctrl+C).\n");
    for (int i = 0; i < started_count; ++i)
    {
        ethercat_stop_master(&masters[i]);
    }

    deleteSharedMemory(g_shm_id, g_shm_msgs);
}
