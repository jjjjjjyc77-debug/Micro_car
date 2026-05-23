/**
 * @file oled_ui.c
 * @brief OLED 多页面仪表盘实现。新增 SPEED 页面（保留老 OLED 左右轮速度显示）。
 */
#include "oled_ui.h"
#include "oled.h"
#include <stdio.h>
#include <string.h>

static I2C_HandleTypeDef *s_hi2c;
static oled_page_t s_user_page = OLED_PAGE_MAIN;
static uint32_t s_last_draw_tick;

/* ---- 浮点 → 字符串（整数化）----
 * 工程链接走 --specs=nano.specs 且无 -u _printf_float，
 * snprintf 的 %f 会被静默丢弃（屏幕显示空白/缺字段）。
 * 这里用整数化方式格式化浮点，与老版本 OLED 一致。
 */
/* 有符号格式：始终带 +/-，结果形如 "+1.234" / "-12.34"。 frac_digits ∈ {1,2,3} */
static void Fmt_FloatS(char *out, size_t sz, float v, uint8_t frac_digits)
{
  long scale = 1L;
  long scaled;
  long abs_scaled;
  long whole;
  long frac;
  char sign;

  if (frac_digits > 3U) { frac_digits = 3U; }
  for (uint8_t i = 0U; i < frac_digits; i++) { scale *= 10L; }

  scaled = (long)((v >= 0.0f) ? ((v * (float)scale) + 0.5f) : ((v * (float)scale) - 0.5f));
  abs_scaled = (scaled < 0) ? -scaled : scaled;
  whole = abs_scaled / scale;
  frac  = abs_scaled % scale;
  sign  = (scaled < 0) ? '-' : '+';

  switch (frac_digits)
  {
    case 1U: (void)snprintf(out, sz, "%c%ld.%01ld", sign, whole, frac); break;
    case 2U: (void)snprintf(out, sz, "%c%ld.%02ld", sign, whole, frac); break;
    case 3U:
    default: (void)snprintf(out, sz, "%c%ld.%03ld", sign, whole, frac); break;
  }
}

/* 无符号格式：负值截到 0，结果形如 "12.3" / "0.50" / "1.234" */
static void Fmt_FloatU(char *out, size_t sz, float v, uint8_t frac_digits)
{
  long scale = 1L;
  long abs_scaled;
  long whole;
  long frac;

  if (v < 0.0f) { v = 0.0f; }
  if (frac_digits > 3U) { frac_digits = 3U; }
  for (uint8_t i = 0U; i < frac_digits; i++) { scale *= 10L; }

  abs_scaled = (long)((v * (float)scale) + 0.5f);
  whole = abs_scaled / scale;
  frac  = abs_scaled % scale;

  switch (frac_digits)
  {
    case 1U: (void)snprintf(out, sz, "%ld.%01ld", whole, frac); break;
    case 2U: (void)snprintf(out, sz, "%ld.%02ld", whole, frac); break;
    case 3U:
    default: (void)snprintf(out, sz, "%ld.%03ld", whole, frac); break;
  }
}

static const char *LidarStateTag(lidar_state_t state)
{
  switch (state)
  {
    case LIDAR_STATE_OK:   return "OK";
    case LIDAR_STATE_LOST: return "LOST";
    default:               return "--";
  }
}

static void DrawStatusBar(const robot_status_t *st, char *line, size_t line_sz)
{
  char vbat[8];
  Fmt_FloatU(vbat, sizeof(vbat), st->battery_v, 1U);
  (void)snprintf(line,
                 line_sz,
                 "AMR %-6s %sV",
                 RobotStatus_SysStateName(st->sys_state),
                 vbat);
  Oled_DrawString(0U, 0U, line);
}

static void DrawPageMain(const robot_status_t *st)
{
  char line[22];
  char b1[8];
  char b2[8];

  DrawStatusBar(st, line, sizeof(line));

  Fmt_FloatU(b1, sizeof(b1), st->battery_v, 1U);
  (void)snprintf(line, sizeof(line), "Bat:%s L:%s", b1, LidarStateTag(st->lidar));
  Oled_DrawString(0U, 10U, line);

  Fmt_FloatS(b1, sizeof(b1), st->x_m, 2U);
  Fmt_FloatS(b2, sizeof(b2), st->y_m, 2U);
  (void)snprintf(line, sizeof(line), "x:%s y:%s", b1, b2);
  Oled_DrawString(0U, 20U, line);

  Fmt_FloatS(b1, sizeof(b1), st->v_mps, 2U);
  (void)snprintf(line, sizeof(line), "th:%03d v:%s", (int)st->theta_deg, b1);
  Oled_DrawString(0U, 30U, line);

  (void)snprintf(line, sizeof(line), "Tgt:%s", st->target);
  Oled_DrawString(0U, 40U, line);

  (void)snprintf(line, sizeof(line), "Path:%s", st->path_status);
  Oled_DrawString(0U, 50U, line);
}

static void DrawPageNav(const robot_status_t *st)
{
  char line[22];

  DrawStatusBar(st, line, sizeof(line));
  Oled_DrawString(0U, 10U, "NAV");

  (void)snprintf(line, sizeof(line), "Mode:%s", st->nav_mode);
  Oled_DrawString(0U, 20U, line);

  (void)snprintf(line, sizeof(line), "Map:%3u%% Fr:%02u",
                 (unsigned int)st->map_pct,
                 (unsigned int)st->frontier_count);
  Oled_DrawString(0U, 30U, line);

  (void)snprintf(line, sizeof(line), "A*:%s", st->astar_found ? "FOUND" : "NONE");
  Oled_DrawString(0U, 40U, line);

  {
    char b[8];
    Fmt_FloatU(b, sizeof(b), st->dist_target_m, 1U);
    (void)snprintf(line, sizeof(line), "Dist:%sm", b);
    Oled_DrawString(0U, 50U, line);
  }
}

static void DrawPageSensor(const robot_status_t *st)
{
  char line[22];

  DrawStatusBar(st, line, sizeof(line));
  Oled_DrawString(0U, 10U, "SENSOR");

  {
    char b[8];
    Fmt_FloatU(b, sizeof(b), st->lidar_hz, 1U);
    (void)snprintf(line, sizeof(line), "LiDAR:%sHz %s", b, LidarStateTag(st->lidar));
    Oled_DrawString(0U, 20U, line);
  }

  (void)snprintf(line, sizeof(line), "EncL:%ld", (long)st->enc_left);
  Oled_DrawString(0U, 30U, line);

  (void)snprintf(line, sizeof(line), "EncR:%ld", (long)st->enc_right);
  Oled_DrawString(0U, 40U, line);

  (void)snprintf(line, sizeof(line), "A0:%3u%% A1:%3u%%",
                 (unsigned int)st->adc_pct[0],
                 (unsigned int)st->adc_pct[1]);
  Oled_DrawString(0U, 50U, line);

  (void)snprintf(line, sizeof(line), "A4:%3u%%", (unsigned int)st->adc_pct[2]);
  Oled_DrawString(0U, 56U, line);
}

static void DrawPageTune(const robot_status_t *st)
{
  char line[22];
  char b[8];

  DrawStatusBar(st, line, sizeof(line));
  Oled_DrawString(0U, 10U, "TUNE");

  Fmt_FloatU(b, sizeof(b), st->tune_kp, 2U);
  (void)snprintf(line, sizeof(line), "Kp:%s", b);
  Oled_DrawString(0U, 20U, line);

  Fmt_FloatU(b, sizeof(b), st->tune_ki, 2U);
  (void)snprintf(line, sizeof(line), "Ki:%s", b);
  Oled_DrawString(0U, 30U, line);

  Fmt_FloatU(b, sizeof(b), st->tune_vmax, 2U);
  (void)snprintf(line, sizeof(line), "Vmax:%s", b);
  Oled_DrawString(0U, 40U, line);

  Oled_DrawString(0U, 50U, "Pot->Kp/Ki/Vmax");
  Oled_DrawString(0U, 56U, "FWD=Next BWD=Prev");
}

/* SPEED 页：保留老 OLED 的左右轮速度显示，作为可切换页面。
 * 格式与 FinalWork3.0_old::Oled_FormatSpeedLine 完全一致：
 *   "L:+0.123 m/s"  /  "R:-0.456 m/s"
 * 通过 Fmt_FloatS（整数化）实现，绕开 nano-newlib 无 %f 的限制。
 */
static void DrawPageSpeed(const robot_status_t *st)
{
  char line[22];
  char bl[10];
  char br[10];
  char bv[10];

  DrawStatusBar(st, line, sizeof(line));
  Oled_DrawString(0U, 10U, "SPEED");

  /* 左右轮：三位小数 */
  Fmt_FloatS(bl, sizeof(bl), st->wheel_speed_left_mps,  3U);
  Fmt_FloatS(br, sizeof(br), st->wheel_speed_right_mps, 3U);

  (void)snprintf(line, sizeof(line), "L:%s m/s", bl);
  Oled_DrawString(0U, 24U, line);

  (void)snprintf(line, sizeof(line), "R:%s m/s", br);
  Oled_DrawString(0U, 36U, line);

  /* 本体线速度（小字小数 2 位） */
  Fmt_FloatS(bv, sizeof(bv), st->v_mps, 2U);
  (void)snprintf(line, sizeof(line), "v:%s m/s", bv);
  Oled_DrawString(0U, 50U, line);
}

static void DrawPageFault(const robot_status_t *st)
{
  char line[22];

  if (st->estop_active != 0U)
  {
    Oled_DrawString(0U, 0U, "!!! E-STOP !!!");
    Oled_DrawString(0U, 12U, "PWM DISABLED");
    Oled_DrawString(0U, 24U, "Release switch");
    Oled_DrawString(0U, 36U, "Press RESET");
    return;
  }

  (void)snprintf(line, sizeof(line), "FAULT %s", RobotStatus_FaultCodeString(st->fault_code));
  Oled_DrawString(0U, 0U, line);
  Oled_DrawString(0U, 12U, RobotStatus_FaultMessage(st->fault_code));
  Oled_DrawString(0U, 24U, st->pwm_enabled ? "Motor: RUN" : "PWM OFF");
  Oled_DrawString(0U, 36U, "Robot stopped");
  Oled_DrawString(0U, 48U, "LEFT to clear");
}

static void DrawActivePage(const robot_status_t *st)
{
  if ((st->fault_active != 0U) || (st->estop_active != 0U))
  {
    DrawPageFault(st);
    return;
  }

  switch (s_user_page)
  {
    case OLED_PAGE_NAV:
      DrawPageNav(st);
      break;
    case OLED_PAGE_SENSOR:
      DrawPageSensor(st);
      break;
    case OLED_PAGE_TUNE:
      DrawPageTune(st);
      break;
    case OLED_PAGE_SPEED:
      DrawPageSpeed(st);
      break;
    case OLED_PAGE_MAIN:
    default:
      DrawPageMain(st);
      break;
  }
}

void OledUI_Init(I2C_HandleTypeDef *hi2c)
{
  s_hi2c = hi2c;
  s_user_page = OLED_PAGE_MAIN;
  s_last_draw_tick = 0U;
  Oled_Init(hi2c);
}

void OledUI_OnPageNext(void)
{
  s_user_page = (oled_page_t)(((uint32_t)s_user_page + 1U) % (uint32_t)OLED_PAGE_COUNT);
}

void OledUI_OnPagePrev(void)
{
  uint32_t cur = (uint32_t)s_user_page;
  uint32_t prev = (cur == 0U) ? ((uint32_t)OLED_PAGE_COUNT - 1U) : (cur - 1U);
  s_user_page = (oled_page_t)prev;
}

void OledUI_OnPageHome(void)
{
  s_user_page = OLED_PAGE_MAIN;
}

void OledUI_ClearFault(void)
{
  robot_status_t st;

  RobotStatus_GetSnapshot(&st);
  st.fault_active = 0U;
  st.fault_code = FAULT_NONE;
  st.estop_active = 0U;
  if (st.sys_state == SYS_STATE_FAULT)
  {
    st.sys_state = SYS_STATE_IDLE;
  }
  RobotStatus_SetSnapshot(&st);
}

oled_page_t OledUI_GetUserPage(void)
{
  return s_user_page;
}

void OledUI_Service(uint32_t now_ms)
{
  robot_status_t st;
  uint32_t period_ms = OLED_UI_PERIOD_MS;

  if (Oled_IsReady() == 0U)
  {
    /* 失联自愈：每 3 秒尝试重 init 一次 */
    if ((s_hi2c != NULL) && ((now_ms % 3000U) < 50U))
    {
      Oled_Init(s_hi2c);
    }
    return;
  }

  RobotStatus_GetSnapshot(&st);

  if ((st.fault_active != 0U) || (st.estop_active != 0U))
  {
    period_ms = 400U;
  }
  else if (s_user_page == OLED_PAGE_TUNE)
  {
    period_ms = 100U;  /* 调参页更快刷新便于手感 */
  }
  else if (s_user_page == OLED_PAGE_SPEED)
  {
    period_ms = 100U;  /* 速度页也快刷 */
  }

  if ((now_ms - s_last_draw_tick) < period_ms)
  {
    return;
  }

  /* I2C 总线忙的话推迟一拍，避免与其它 I2C 设备冲突 */
  if ((s_hi2c != NULL) && (HAL_I2C_GetState(s_hi2c) != HAL_I2C_STATE_READY))
  {
    return;
  }

  s_last_draw_tick = now_ms;
  Oled_Clear();
  DrawActivePage(&st);
  Oled_MarkDirty();
  Oled_RefreshIfDirty();

  if (Oled_IsReady() == 0U)
  {
    st.fault_active = 1U;
    st.fault_code = FAULT_F06_OLED_I2C;
    st.sys_state = SYS_STATE_FAULT;
    RobotStatus_SetSnapshot(&st);
  }
}
