/**
 * @file robot_status.c
 */
#include "robot_status.h"
#include <string.h>

static robot_status_t s_status;

void RobotStatus_SetSnapshot(const robot_status_t *status)
{
  if (status == NULL)
  {
    return;
  }

  s_status = *status;
}

void RobotStatus_GetSnapshot(robot_status_t *status)
{
  if (status == NULL)
  {
    return;
  }

  *status = s_status;
}

const char *RobotStatus_SysStateName(sys_state_t state)
{
  switch (state)
  {
    case SYS_STATE_IDLE:       return "IDLE";
    case SYS_STATE_RUN_MANUAL: return "RUN_MAN";
    case SYS_STATE_RUN_AUTO:   return "RUN_AUTO";
    case SYS_STATE_RETURN:     return "RETURN";
    case SYS_STATE_FAULT:      return "FAULT";
    case SYS_STATE_ESTOP:      return "ESTOP";
    default:                   return "UNK";
  }
}

const char *RobotStatus_FaultCodeString(fault_code_t code)
{
  switch (code)
  {
    case FAULT_F01_LIDAR_TIMEOUT: return "F01";
    case FAULT_F02_ENCODER_STALL: return "F02";
    case FAULT_F03_PLANNER_FAIL:  return "F03";
    case FAULT_F04_LOW_BATTERY:   return "F04";
    case FAULT_F05_MOTOR_LIMIT:   return "F05";
    case FAULT_F06_OLED_I2C:      return "F06";
    default:                      return "---";
  }
}

const char *RobotStatus_FaultMessage(fault_code_t code)
{
  switch (code)
  {
    case FAULT_F01_LIDAR_TIMEOUT: return "LIDAR TIMEOUT";
    case FAULT_F02_ENCODER_STALL: return "ENCODER STALL";
    case FAULT_F03_PLANNER_FAIL:  return "PLANNER FAIL";
    case FAULT_F04_LOW_BATTERY:   return "LOW BATTERY";
    case FAULT_F05_MOTOR_LIMIT:   return "MOTOR LIMIT";
    case FAULT_F06_OLED_I2C:      return "OLED I2C ERR";
    default:                      return "UNKNOWN";
  }
}
