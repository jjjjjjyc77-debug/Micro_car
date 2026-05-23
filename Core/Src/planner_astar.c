#include "planner_astar.h"

#include "slam.h"
#include <math.h>
#include <string.h>

#define ASTAR_CELL_COUNT       ((uint16_t)(NAV_MAP_W * NAV_MAP_H))
#define ASTAR_INDEX_INVALID    0xFFFFU
#define ASTAR_STATE_OPEN       0x01U
#define ASTAR_STATE_CLOSED     0x02U
#define ASTAR_PARENT_INVALID   0xFFU

static uint8_t s_blocked[ASTAR_CELL_COUNT];
static uint8_t s_state[ASTAR_CELL_COUNT];
static uint8_t s_parent_dir[ASTAR_CELL_COUNT];
static uint16_t s_g_cost[ASTAR_CELL_COUNT];
static uint16_t s_heap[ASTAR_CELL_COUNT];
static uint16_t s_heap_pos[ASTAR_CELL_COUNT];
static uint16_t s_heap_count;
static uint16_t s_last_inflated_cells;
static uint16_t s_goal_x;
static uint16_t s_goal_y;

static const int8_t s_dx[8] = { 1, 1, 0, -1, -1, -1, 0, 1 };
static const int8_t s_dy[8] = { 0, 1, 1, 1, 0, -1, -1, -1 };
static const uint8_t s_move_cost[8] =
{
  NAV_ASTAR_COST_STRAIGHT,
  NAV_ASTAR_COST_DIAGONAL,
  NAV_ASTAR_COST_STRAIGHT,
  NAV_ASTAR_COST_DIAGONAL,
  NAV_ASTAR_COST_STRAIGHT,
  NAV_ASTAR_COST_DIAGONAL,
  NAV_ASTAR_COST_STRAIGHT,
  NAV_ASTAR_COST_DIAGONAL
};

static uint16_t Astar_Index(uint16_t gx, uint16_t gy)
{
  return (uint16_t)((gy * (uint16_t)NAV_MAP_W) + gx);
}

static void Astar_PointFromIndex(uint16_t index, uint16_t *gx, uint16_t *gy)
{
  *gx = (uint16_t)(index % (uint16_t)NAV_MAP_W);
  *gy = (uint16_t)(index / (uint16_t)NAV_MAP_W);
}

static uint8_t Astar_IsInside(int16_t gx, int16_t gy)
{
  return ((gx >= 0) && (gy >= 0) &&
          (gx < (int16_t)NAV_MAP_W) && (gy < (int16_t)NAV_MAP_H)) ? 1U : 0U;
}

static uint16_t Astar_AbsDiff(uint16_t a, uint16_t b)
{
  return (a > b) ? (uint16_t)(a - b) : (uint16_t)(b - a);
}

static uint16_t Astar_Heuristic(uint16_t gx, uint16_t gy)
{
  uint16_t dx = Astar_AbsDiff(gx, s_goal_x);
  uint16_t dy = Astar_AbsDiff(gy, s_goal_y);
  uint16_t diag = (dx < dy) ? dx : dy;
  uint16_t straight = (uint16_t)((dx > dy) ? (dx - dy) : (dy - dx));

  return (uint16_t)((diag * NAV_ASTAR_COST_DIAGONAL) +
                    (straight * NAV_ASTAR_COST_STRAIGHT));
}

static uint16_t Astar_FCost(uint16_t index)
{
  uint16_t gx;
  uint16_t gy;

  Astar_PointFromIndex(index, &gx, &gy);
  return (uint16_t)(s_g_cost[index] + Astar_Heuristic(gx, gy));
}

static uint8_t Astar_HeapLess(uint16_t a, uint16_t b)
{
  uint16_t fa = Astar_FCost(a);
  uint16_t fb = Astar_FCost(b);

  if (fa != fb)
  {
    return (fa < fb) ? 1U : 0U;
  }

  return (s_g_cost[a] > s_g_cost[b]) ? 1U : 0U;
}

static void Astar_HeapSwap(uint16_t a_pos, uint16_t b_pos)
{
  uint16_t tmp = s_heap[a_pos];

  s_heap[a_pos] = s_heap[b_pos];
  s_heap[b_pos] = tmp;
  s_heap_pos[s_heap[a_pos]] = a_pos;
  s_heap_pos[s_heap[b_pos]] = b_pos;
}

static void Astar_HeapBubbleUp(uint16_t pos)
{
  while (pos > 0U)
  {
    uint16_t parent = (uint16_t)((pos - 1U) / 2U);

    if (Astar_HeapLess(s_heap[pos], s_heap[parent]) == 0U)
    {
      break;
    }

    Astar_HeapSwap(pos, parent);
    pos = parent;
  }
}

static void Astar_HeapBubbleDown(uint16_t pos)
{
  for (;;)
  {
    uint16_t left = (uint16_t)((pos * 2U) + 1U);
    uint16_t right = (uint16_t)(left + 1U);
    uint16_t best = pos;

    if ((left < s_heap_count) && (Astar_HeapLess(s_heap[left], s_heap[best]) != 0U))
    {
      best = left;
    }
    if ((right < s_heap_count) && (Astar_HeapLess(s_heap[right], s_heap[best]) != 0U))
    {
      best = right;
    }
    if (best == pos)
    {
      break;
    }

    Astar_HeapSwap(pos, best);
    pos = best;
  }
}

static uint8_t Astar_HeapPushOrUpdate(uint16_t index)
{
  uint16_t pos = s_heap_pos[index];

  if (pos != ASTAR_INDEX_INVALID)
  {
    Astar_HeapBubbleUp(pos);
    return 1U;
  }

  if (s_heap_count >= ASTAR_CELL_COUNT)
  {
    return 0U;
  }

  pos = s_heap_count;
  s_heap_count++;
  s_heap[pos] = index;
  s_heap_pos[index] = pos;
  s_state[index] |= ASTAR_STATE_OPEN;
  Astar_HeapBubbleUp(pos);
  return 1U;
}

static uint8_t Astar_HeapPop(uint16_t *index)
{
  if ((index == NULL) || (s_heap_count == 0U))
  {
    return 0U;
  }

  *index = s_heap[0];
  s_heap_pos[*index] = ASTAR_INDEX_INVALID;
  s_heap_count--;

  if (s_heap_count > 0U)
  {
    s_heap[0] = s_heap[s_heap_count];
    s_heap_pos[s_heap[0]] = 0U;
    Astar_HeapBubbleDown(0U);
  }

  return 1U;
}

static void Astar_ResetSearch(void)
{
  for (uint16_t i = 0U; i < ASTAR_CELL_COUNT; i++)
  {
    s_state[i] = 0U;
    s_parent_dir[i] = ASTAR_PARENT_INVALID;
    s_g_cost[i] = ASTAR_INDEX_INVALID;
    s_heap_pos[i] = ASTAR_INDEX_INVALID;
  }

  s_heap_count = 0U;
}

static uint8_t Astar_HasLineOfSight(uint16_t from_index, uint16_t to_index)
{
  uint16_t from_x;
  uint16_t from_y;
  uint16_t to_x;
  uint16_t to_y;
  int16_t x0;
  int16_t y0;
  int16_t x1;
  int16_t y1;
  int16_t dx;
  int16_t dy;
  int16_t sx;
  int16_t sy;
  int16_t err;

  Astar_PointFromIndex(from_index, &from_x, &from_y);
  Astar_PointFromIndex(to_index, &to_x, &to_y);

  x0 = (int16_t)from_x;
  y0 = (int16_t)from_y;
  x1 = (int16_t)to_x;
  y1 = (int16_t)to_y;
  dx = (x1 > x0) ? (int16_t)(x1 - x0) : (int16_t)(x0 - x1);
  dy = (y1 > y0) ? (int16_t)(y1 - y0) : (int16_t)(y0 - y1);
  sx = (x0 < x1) ? 1 : -1;
  sy = (y0 < y1) ? 1 : -1;
  err = (int16_t)(dx - dy);

  for (;;)
  {
    if (s_blocked[Astar_Index((uint16_t)x0, (uint16_t)y0)] != 0U)
    {
      return 0U;
    }
    if ((x0 == x1) && (y0 == y1))
    {
      break;
    }

    {
      int16_t e2 = (int16_t)(2 * err);
      if (e2 > -dy)
      {
        err = (int16_t)(err - dy);
        x0 = (int16_t)(x0 + sx);
      }
      if (e2 < dx)
      {
        err = (int16_t)(err + dx);
        y0 = (int16_t)(y0 + sy);
      }
    }
  }

  return 1U;
}

static PlannerAstarStatus_t Astar_AppendWaypoint(PlannerAstarPath_t *path, uint16_t index)
{
  uint16_t gx;
  uint16_t gy;

  if (path->count >= NAV_ASTAR_MAX_PATH)
  {
    return PLANNER_ASTAR_PATH_TOO_LONG;
  }

  Astar_PointFromIndex(index, &gx, &gy);
  path->points[path->count].x = gx;
  path->points[path->count].y = gy;
  path->count++;
  return PLANNER_ASTAR_OK;
}

static uint16_t Astar_RawAt(uint16_t raw_len, uint16_t forward_pos)
{
  return s_heap[(uint16_t)(raw_len - 1U - forward_pos)];
}

static PlannerAstarStatus_t Astar_CompressPath(uint16_t raw_len, PlannerAstarPath_t *path)
{
  uint16_t pos = 0U;

  path->count = 0U;
  if (raw_len == 0U)
  {
    return PLANNER_ASTAR_NO_PATH;
  }

  if (Astar_AppendWaypoint(path, Astar_RawAt(raw_len, 0U)) != PLANNER_ASTAR_OK)
  {
    return PLANNER_ASTAR_PATH_TOO_LONG;
  }

  while ((uint16_t)(pos + 1U) < raw_len)
  {
    uint16_t best = (uint16_t)(pos + 1U);
    uint16_t candidate = (uint16_t)(raw_len - 1U);

    while (candidate > best)
    {
      if (Astar_HasLineOfSight(Astar_RawAt(raw_len, pos), Astar_RawAt(raw_len, candidate)) != 0U)
      {
        best = candidate;
        break;
      }
      candidate--;
    }

    if (Astar_AppendWaypoint(path, Astar_RawAt(raw_len, best)) != PLANNER_ASTAR_OK)
    {
      return PLANNER_ASTAR_PATH_TOO_LONG;
    }
    pos = best;
  }

  return PLANNER_ASTAR_OK;
}

static PlannerAstarStatus_t Astar_BuildPath(uint16_t start_index,
                                            uint16_t goal_index,
                                            PlannerAstarPath_t *path,
                                            PlannerAstarStats_t *stats)
{
  uint16_t current = goal_index;
  uint16_t raw_len = 0U;

  for (;;)
  {
    uint16_t gx;
    uint16_t gy;

    if (raw_len >= ASTAR_CELL_COUNT)
    {
      return PLANNER_ASTAR_NO_PATH;
    }

    s_heap[raw_len] = current;
    raw_len++;

    if (current == start_index)
    {
      break;
    }

    if (s_parent_dir[current] == ASTAR_PARENT_INVALID)
    {
      return PLANNER_ASTAR_NO_PATH;
    }

    Astar_PointFromIndex(current, &gx, &gy);
    gx = (uint16_t)((int16_t)gx + (int16_t)s_dx[s_parent_dir[current]]);
    gy = (uint16_t)((int16_t)gy + (int16_t)s_dy[s_parent_dir[current]]);
    current = Astar_Index(gx, gy);
  }

  if (stats != NULL)
  {
    stats->raw_nodes = raw_len;
    stats->total_cost = s_g_cost[goal_index];
  }

  return Astar_CompressPath(raw_len, path);
}

static void Astar_SetStats(PlannerAstarStats_t *stats,
                           PlannerAstarStatus_t status,
                           uint16_t expanded_nodes)
{
  if (stats == NULL)
  {
    return;
  }

  stats->status = status;
  stats->expanded_nodes = expanded_nodes;
  stats->inflated_cells = s_last_inflated_cells;
}

void PlannerAstar_Init(void)
{
  (void)memset(s_blocked, 0, sizeof(s_blocked));
  Astar_ResetSearch();
  s_last_inflated_cells = 0U;
}

uint16_t PlannerAstar_RebuildCostmap(uint8_t block_unknown)
{
  uint16_t inflated = 0U;

  (void)memset(s_blocked, 0, sizeof(s_blocked));

  for (uint16_t index = 0U; index < ASTAR_CELL_COUNT; index++)
  {
    uint8_t cell = Slam_GetMapCell(index);

    if (cell == (uint8_t)SLAM_CELL_UNKNOWN)
    {
      if (block_unknown != 0U)
      {
        s_blocked[index] = 1U;
      }
    }
    else if (cell == (uint8_t)SLAM_CELL_OCC)
    {
      uint16_t ox;
      uint16_t oy;
      int16_t radius = (int16_t)NAV_ASTAR_INFLATE_RADIUS_CELLS;

      Astar_PointFromIndex(index, &ox, &oy);

      for (int16_t dy = (int16_t)-radius; dy <= radius; dy++)
      {
        for (int16_t dx = (int16_t)-radius; dx <= radius; dx++)
        {
          int16_t nx = (int16_t)((int16_t)ox + dx);
          int16_t ny = (int16_t)((int16_t)oy + dy);

          if ((Astar_IsInside(nx, ny) != 0U) &&
              (((dx * dx) + (dy * dy)) <= (radius * radius)))
          {
            uint16_t inflated_index = Astar_Index((uint16_t)nx, (uint16_t)ny);

            if (s_blocked[inflated_index] == 0U)
            {
              inflated++;
            }
            s_blocked[inflated_index] = 1U;
          }
        }
      }
    }
    else
    {
      /* Free cells remain traversable unless inflated by a later obstacle. */
    }
  }

  s_last_inflated_cells = inflated;
  return inflated;
}

uint8_t PlannerAstar_WorldToGrid(int32_t x_mm, int32_t y_mm, uint16_t *gx, uint16_t *gy)
{
  int32_t x_rel;
  int32_t y_rel;

  if ((gx == NULL) || (gy == NULL))
  {
    return 0U;
  }

  x_rel = x_mm + NAV_MAP_ORIGIN_X_MM;
  y_rel = y_mm + NAV_MAP_ORIGIN_Y_MM;

  if ((x_rel < 0) || (y_rel < 0) ||
      (x_rel >= (int32_t)(NAV_MAP_W * NAV_MAP_RES_MM)) ||
      (y_rel >= (int32_t)(NAV_MAP_H * NAV_MAP_RES_MM)))
  {
    return 0U;
  }

  *gx = (uint16_t)(x_rel / (int32_t)NAV_MAP_RES_MM);
  *gy = (uint16_t)(y_rel / (int32_t)NAV_MAP_RES_MM);
  return 1U;
}

void PlannerAstar_GridToWorld(uint16_t gx, uint16_t gy, int32_t *x_mm, int32_t *y_mm)
{
  if (x_mm != NULL)
  {
    *x_mm = ((int32_t)gx * (int32_t)NAV_MAP_RES_MM) -
            NAV_MAP_ORIGIN_X_MM +
            ((int32_t)NAV_MAP_RES_MM / 2);
  }
  if (y_mm != NULL)
  {
    *y_mm = ((int32_t)gy * (int32_t)NAV_MAP_RES_MM) -
            NAV_MAP_ORIGIN_Y_MM +
            ((int32_t)NAV_MAP_RES_MM / 2);
  }
}

uint8_t PlannerAstar_IsCellBlocked(uint16_t gx, uint16_t gy)
{
  if ((gx >= (uint16_t)NAV_MAP_W) || (gy >= (uint16_t)NAV_MAP_H))
  {
    return 1U;
  }

  return s_blocked[Astar_Index(gx, gy)];
}

PlannerAstarStatus_t PlannerAstar_PlanGrid(uint16_t start_x,
                                           uint16_t start_y,
                                           uint16_t goal_x,
                                           uint16_t goal_y,
                                           uint8_t block_unknown,
                                           PlannerAstarPath_t *path,
                                           PlannerAstarStats_t *stats)
{
  uint16_t start_index;
  uint16_t goal_index;
  uint16_t expanded = 0U;
  PlannerAstarStatus_t status;

  if (path == NULL)
  {
    Astar_SetStats(stats, PLANNER_ASTAR_INVALID_ARG, 0U);
    return PLANNER_ASTAR_INVALID_ARG;
  }

  path->count = 0U;
  if (stats != NULL)
  {
    (void)memset(stats, 0, sizeof(*stats));
  }

  if ((start_x >= (uint16_t)NAV_MAP_W) || (start_y >= (uint16_t)NAV_MAP_H) ||
      (goal_x >= (uint16_t)NAV_MAP_W) || (goal_y >= (uint16_t)NAV_MAP_H))
  {
    Astar_SetStats(stats, PLANNER_ASTAR_OUT_OF_BOUNDS, 0U);
    return PLANNER_ASTAR_OUT_OF_BOUNDS;
  }

  (void)PlannerAstar_RebuildCostmap(block_unknown);
  start_index = Astar_Index(start_x, start_y);
  goal_index = Astar_Index(goal_x, goal_y);

  if (s_blocked[start_index] != 0U)
  {
    Astar_SetStats(stats, PLANNER_ASTAR_START_BLOCKED, 0U);
    return PLANNER_ASTAR_START_BLOCKED;
  }
  if (s_blocked[goal_index] != 0U)
  {
    Astar_SetStats(stats, PLANNER_ASTAR_GOAL_BLOCKED, 0U);
    return PLANNER_ASTAR_GOAL_BLOCKED;
  }

  Astar_ResetSearch();
  s_goal_x = goal_x;
  s_goal_y = goal_y;
  s_g_cost[start_index] = 0U;
  if (Astar_HeapPushOrUpdate(start_index) == 0U)
  {
    Astar_SetStats(stats, PLANNER_ASTAR_NO_PATH, 0U);
    return PLANNER_ASTAR_NO_PATH;
  }

  while (s_heap_count > 0U)
  {
    uint16_t current;
    uint16_t cx;
    uint16_t cy;

    (void)Astar_HeapPop(&current);
    if ((s_state[current] & ASTAR_STATE_CLOSED) != 0U)
    {
      continue;
    }

    s_state[current] |= ASTAR_STATE_CLOSED;
    expanded++;

    if (current == goal_index)
    {
      status = Astar_BuildPath(start_index, goal_index, path, stats);
      Astar_SetStats(stats, status, expanded);
      return status;
    }

    Astar_PointFromIndex(current, &cx, &cy);
    for (uint8_t dir = 0U; dir < 8U; dir++)
    {
      int16_t nx = (int16_t)((int16_t)cx + (int16_t)s_dx[dir]);
      int16_t ny = (int16_t)((int16_t)cy + (int16_t)s_dy[dir]);
      uint16_t neighbor;
      uint16_t tentative_g;

      if (Astar_IsInside(nx, ny) == 0U)
      {
        continue;
      }

      neighbor = Astar_Index((uint16_t)nx, (uint16_t)ny);
      if ((s_blocked[neighbor] != 0U) ||
          ((s_state[neighbor] & ASTAR_STATE_CLOSED) != 0U))
      {
        continue;
      }

      if ((s_dx[dir] != 0) && (s_dy[dir] != 0))
      {
        uint16_t side_a = Astar_Index((uint16_t)nx, cy);
        uint16_t side_b = Astar_Index(cx, (uint16_t)ny);

        if ((s_blocked[side_a] != 0U) || (s_blocked[side_b] != 0U))
        {
          continue;
        }
      }

      tentative_g = (uint16_t)(s_g_cost[current] + s_move_cost[dir]);
      if (tentative_g >= s_g_cost[neighbor])
      {
        continue;
      }

      s_g_cost[neighbor] = tentative_g;
      s_parent_dir[neighbor] = (uint8_t)((dir + 4U) & 0x07U);
      if (Astar_HeapPushOrUpdate(neighbor) == 0U)
      {
        Astar_SetStats(stats, PLANNER_ASTAR_NO_PATH, expanded);
        return PLANNER_ASTAR_NO_PATH;
      }
    }
  }

  Astar_SetStats(stats, PLANNER_ASTAR_NO_PATH, expanded);
  return PLANNER_ASTAR_NO_PATH;
}

PlannerAstarStatus_t PlannerAstar_PlanWorld(int32_t start_x_mm,
                                            int32_t start_y_mm,
                                            int32_t goal_x_mm,
                                            int32_t goal_y_mm,
                                            uint8_t block_unknown,
                                            PlannerAstarWorldPath_t *path,
                                            PlannerAstarStats_t *stats)
{
  PlannerAstarPath_t grid_path;
  uint16_t start_x;
  uint16_t start_y;
  uint16_t goal_x;
  uint16_t goal_y;
  PlannerAstarStatus_t status;

  if (path == NULL)
  {
    Astar_SetStats(stats, PLANNER_ASTAR_INVALID_ARG, 0U);
    return PLANNER_ASTAR_INVALID_ARG;
  }

  path->count = 0U;
  if ((PlannerAstar_WorldToGrid(start_x_mm, start_y_mm, &start_x, &start_y) == 0U) ||
      (PlannerAstar_WorldToGrid(goal_x_mm, goal_y_mm, &goal_x, &goal_y) == 0U))
  {
    Astar_SetStats(stats, PLANNER_ASTAR_OUT_OF_BOUNDS, 0U);
    return PLANNER_ASTAR_OUT_OF_BOUNDS;
  }

  status = PlannerAstar_PlanGrid(start_x,
                                 start_y,
                                 goal_x,
                                 goal_y,
                                 block_unknown,
                                 &grid_path,
                                 stats);
  if ((status != PLANNER_ASTAR_OK) && (status != PLANNER_ASTAR_PATH_TOO_LONG))
  {
    return status;
  }

  path->count = grid_path.count;
  for (uint16_t i = 0U; i < grid_path.count; i++)
  {
    PlannerAstar_GridToWorld(grid_path.points[i].x,
                             grid_path.points[i].y,
                             &path->points[i].x_mm,
                             &path->points[i].y_mm);
  }

  return status;
}

uint8_t PlannerAstar_SelectLocalGoal(const PlannerAstarWorldPath_t *path,
                                     int32_t cur_x_mm,
                                     int32_t cur_y_mm,
                                     uint16_t look_ahead_mm,
                                     PlannerAstarWorldPoint_t *local_goal)
{
  float cur_x_m;
  float cur_y_m;
  float look_ahead_m;

  if ((path == NULL) || (local_goal == NULL) || (path->count == 0U))
  {
    return 0U;
  }

  cur_x_m = (float)cur_x_mm / 1000.0f;
  cur_y_m = (float)cur_y_mm / 1000.0f;
  look_ahead_m = (float)look_ahead_mm / 1000.0f;

  for (uint16_t i = 0U; i < path->count; i++)
  {
    float px_m = (float)path->points[i].x_mm / 1000.0f;
    float py_m = (float)path->points[i].y_mm / 1000.0f;
    float dist_m = hypotf(px_m - cur_x_m, py_m - cur_y_m);

    if (dist_m >= look_ahead_m)
    {
      local_goal->x_mm = path->points[i].x_mm;
      local_goal->y_mm = path->points[i].y_mm;
      return 1U;
    }
  }

  local_goal->x_mm = path->points[path->count - 1U].x_mm;
  local_goal->y_mm = path->points[path->count - 1U].y_mm;
  return 1U;
}
