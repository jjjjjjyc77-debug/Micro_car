#ifndef PLANNER_ASTAR_H
#define PLANNER_ASTAR_H

#include "nav_config.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
  PLANNER_ASTAR_OK = 0,
  PLANNER_ASTAR_INVALID_ARG,
  PLANNER_ASTAR_OUT_OF_BOUNDS,
  PLANNER_ASTAR_START_BLOCKED,
  PLANNER_ASTAR_GOAL_BLOCKED,
  PLANNER_ASTAR_NO_PATH,
  PLANNER_ASTAR_PATH_TOO_LONG
} PlannerAstarStatus_t;

typedef struct
{
  uint16_t x;
  uint16_t y;
} PlannerAstarGridPoint_t;

typedef struct
{
  int32_t x_mm;
  int32_t y_mm;
} PlannerAstarWorldPoint_t;

typedef struct
{
  uint16_t count;
  PlannerAstarGridPoint_t points[NAV_ASTAR_MAX_PATH];
} PlannerAstarPath_t;

typedef struct
{
  uint16_t count;
  PlannerAstarWorldPoint_t points[NAV_ASTAR_MAX_PATH];
} PlannerAstarWorldPath_t;

typedef struct
{
  PlannerAstarStatus_t status;
  uint16_t expanded_nodes;
  uint16_t raw_nodes;
  uint16_t inflated_cells;
  uint16_t total_cost;
} PlannerAstarStats_t;

void PlannerAstar_Init(void);
uint16_t PlannerAstar_RebuildCostmap(uint8_t block_unknown);
uint8_t PlannerAstar_WorldToGrid(int32_t x_mm, int32_t y_mm, uint16_t *gx, uint16_t *gy);
void PlannerAstar_GridToWorld(uint16_t gx, uint16_t gy, int32_t *x_mm, int32_t *y_mm);
uint8_t PlannerAstar_IsCellBlocked(uint16_t gx, uint16_t gy);

PlannerAstarStatus_t PlannerAstar_PlanGrid(uint16_t start_x,
                                           uint16_t start_y,
                                           uint16_t goal_x,
                                           uint16_t goal_y,
                                           uint8_t block_unknown,
                                           PlannerAstarPath_t *path,
                                           PlannerAstarStats_t *stats);

PlannerAstarStatus_t PlannerAstar_PlanWorld(int32_t start_x_mm,
                                            int32_t start_y_mm,
                                            int32_t goal_x_mm,
                                            int32_t goal_y_mm,
                                            uint8_t block_unknown,
                                            PlannerAstarWorldPath_t *path,
                                            PlannerAstarStats_t *stats);

uint8_t PlannerAstar_SelectLocalGoal(const PlannerAstarWorldPath_t *path,
                                     int32_t cur_x_mm,
                                     int32_t cur_y_mm,
                                     uint16_t look_ahead_mm,
                                     PlannerAstarWorldPoint_t *local_goal);

#ifdef __cplusplus
}
#endif

#endif /* PLANNER_ASTAR_H */
