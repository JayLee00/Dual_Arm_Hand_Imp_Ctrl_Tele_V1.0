
if(KISTAR_FRANKA_ENABLED)
  set(SOURCES Dual_Arm_Hand_Imp_Ctrl_V1_0.cpp)

  add_executable(Dual_Arm_Hand_Imp_Ctrl_V1_0 ${SOURCES})
  target_link_libraries(Dual_Arm_Hand_Imp_Ctrl_V1_0 kistar_hand_base)
  install(TARGETS Dual_Arm_Hand_Imp_Ctrl_V1_0 DESTINATION bin)
else()
  message(STATUS "Skipping Dual_Arm_Hand_Imp_Ctrl_V1_0 executable: Franka module disabled")
endif()
