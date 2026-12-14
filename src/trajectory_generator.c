#include "rocket_api.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

/* --- Paramètres de la grille --- */
#define GRID_COLS 60
#define GRID_ROWS 40
#define MARGIN    20.0   /* marge supplémentaire autour des obstacles */

/* --- A* --- */
#define MAX_NODES (GRID_COLS * GRID_ROWS)

typedef struct {
    int  col, row;
    double g, f;
    int  parent;
} AStarNode;

static int open_set[MAX_NODES];
static int open_size;
static int closed[MAX_NODES];
static AStarNode nodes[MAX_NODES];
static int grid_blocked[GRID_ROWS][GRID_COLS];

/* ------------------------------------------------------------------ */
static int idx(int col, int row) { return row * GRID_COLS + col; }

static void build_grid(const PlanningProblem *p) {
    double cell_w = p->width  / GRID_COLS;
    double cell_h = p->height / GRID_ROWS;
    double safe   = p->rocket_radius + MARGIN;

    memset(grid_blocked, 0, sizeof(grid_blocked));

    for (int r = 0; r < GRID_ROWS; r++) {
        for (int c = 0; c < GRID_COLS; c++) {
            double cx = (c + 0.5) * cell_w;
            double cy = (r + 0.5) * cell_h;
            for (int o = 0; o < p->obstacle_count; o++) {
                double dx = cx - p->obstacles[o].center.x;
                double dy = cy - p->obstacles[o].center.y;
                if (sqrt(dx*dx + dy*dy) < p->obstacles[o].radius + safe) {
                    grid_blocked[r][c] = 1;
                    break;
                }
            }
        }
    }
}

static double heuristic(int c1, int r1, int c2, int r2) {
    double dc = c1 - c2, dr = r1 - r2;
    return sqrt(dc*dc + dr*dr);
}

/* Mini heap (open set) */
static void heap_push(int node_idx, double f) {
    open_set[open_size++] = node_idx;
    /* bubble up */
    int i = open_size - 1;
    while (i > 0) {
        int parent = (i - 1) / 2;
        if (nodes[open_set[parent]].f <= nodes[open_set[i]].f) break;
        int tmp = open_set[parent]; open_set[parent] = open_set[i]; open_set[i] = tmp;
        i = parent;
    }
}

static int heap_pop(void) {
    int best = open_set[0];
    open_set[0] = open_set[--open_size];
    /* bubble down */
    int i = 0;
    while (1) {
        int l = 2*i+1, r = 2*i+2, smallest = i;
        if (l < open_size && nodes[open_set[l]].f < nodes[open_set[smallest]].f) smallest = l;
        if (r < open_size && nodes[open_set[r]].f < nodes[open_set[smallest]].f) smallest = r;
        if (smallest == i) break;
        int tmp = open_set[smallest]; open_set[smallest] = open_set[i]; open_set[i] = tmp;
        i = smallest;
    }
    return best;
}

/* ------------------------------------------------------------------ */
void generate_trajectory(const PlanningProblem *problem, Trajectory *trajectory)
{
    double cell_w = problem->width  / GRID_COLS;
    double cell_h = problem->height / GRID_ROWS;

    build_grid(problem);

    /* Convertir start/goal en cellules */
    int sc = (int)(problem->start.x / cell_w);
    int sr = (int)(problem->start.y / cell_h);
    int gc = (int)(problem->goal.x  / cell_w);
    int gr = (int)(problem->goal.y  / cell_h);

    /* Clamp */
    sc = sc < 0 ? 0 : sc >= GRID_COLS ? GRID_COLS-1 : sc;
    sr = sr < 0 ? 0 : sr >= GRID_ROWS ? GRID_ROWS-1 : sr;
    gc = gc < 0 ? 0 : gc >= GRID_COLS ? GRID_COLS-1 : gc;
    gr = gr < 0 ? 0 : gr >= GRID_ROWS ? GRID_ROWS-1 : gr;

    /* Init A* */
    memset(closed, 0, sizeof(closed));
    for (int i = 0; i < MAX_NODES; i++) {
        nodes[i].g = 1e18;
        nodes[i].parent = -1;
    }
    open_size = 0;

    int start_idx = idx(sc, sr);
    nodes[start_idx].col = sc; nodes[start_idx].row = sr;
    nodes[start_idx].g = 0;
    nodes[start_idx].f = heuristic(sc, sr, gc, gr);
    heap_push(start_idx, nodes[start_idx].f);

    int found = 0;

    /* Directions : 8-connexité */
    int dc[] = {-1,0,1,-1,1,-1,0,1};
    int dr[] = {-1,-1,-1,0,0,1,1,1};
    double cost[] = {1.414,1,1.414,1,1,1.414,1,1.414};

    while (open_size > 0) {
        int cur = heap_pop();
        if (closed[cur]) continue;
        closed[cur] = 1;

        int cc = nodes[cur].col, cr = nodes[cur].row;
        if (cc == gc && cr == gr) { found = 1; break; }

        for (int d = 0; d < 8; d++) {
            int nc = cc + dc[d], nr = cr + dr[d];
            if (nc < 0 || nc >= GRID_COLS || nr < 0 || nr >= GRID_ROWS) continue;
            if (grid_blocked[nr][nc]) continue;
            int nidx = idx(nc, nr);
            if (closed[nidx]) continue;

            double ng = nodes[cur].g + cost[d];
            if (ng < nodes[nidx].g) {
                nodes[nidx].col = nc; nodes[nidx].row = nr;
                nodes[nidx].g = ng;
                nodes[nidx].f = ng + heuristic(nc, nr, gc, gr);
                nodes[nidx].parent = cur;
                heap_push(nidx, nodes[nidx].f);
            }
        }
    }

    /* Reconstruire le chemin */
    int path[MAX_NODES], path_len = 0;
    if (found) {
        int cur = idx(gc, gr);
        while (cur != -1 && path_len < MAX_NODES) {
            path[path_len++] = cur;
            cur = nodes[cur].parent;
        }
        /* Inverser */
        for (int i = 0; i < path_len / 2; i++) {
            int tmp = path[i]; path[i] = path[path_len-1-i]; path[path_len-1-i] = tmp;
        }
    }

    /* Convertir en waypoints (on sous-échantillonne si trop long) */
    int step = path_len > MAX_WAYPOINTS ? path_len / MAX_WAYPOINTS + 1 : 1;
    int wcount = 0;

    for (int i = 0; i < path_len && wcount < MAX_WAYPOINTS - 1; i += step) {
        int c = nodes[path[i]].col, r = nodes[path[i]].row;
        trajectory->waypoints[wcount].x = (c + 0.5) * cell_w;
        trajectory->waypoints[wcount].y = (r + 0.5) * cell_h;
        wcount++;
    }
    /* Forcer le goal exact en dernier waypoint */
    if (wcount < MAX_WAYPOINTS) {
        trajectory->waypoints[wcount].x = problem->goal.x;
        trajectory->waypoints[wcount].y = problem->goal.y;
        wcount++;
    }

    trajectory->waypoint_count = wcount > 0 ? wcount : 0;

    /* Fallback : ligne droite si A* échoue */
    if (!found || wcount == 0) {
        int N = 10;
        trajectory->waypoint_count = N;
        for (int i = 0; i < N; i++) {
            double t = (double)i / (double)(N - 1);
            trajectory->waypoints[i].x = problem->start.x + t * (problem->goal.x - problem->start.x);
            trajectory->waypoints[i].y = problem->start.y + t * (problem->goal.y - problem->start.y);
        }
    }

    /* Graph pour visualisation (les noeuds du chemin) */
    int gcount = 0;
    for (int i = 0; i < path_len && gcount < MAX_GRAPH_NODES; i++) {
        int c = nodes[path[i]].col, r = nodes[path[i]].row;
        trajectory->graph_nodes[gcount].x = (c + 0.5) * cell_w;
        trajectory->graph_nodes[gcount].y = (r + 0.5) * cell_h;
        gcount++;
    }
    trajectory->graph_node_count = gcount;

    int ecount = 0;
    for (int i = 0; i + 1 < gcount && ecount < MAX_GRAPH_EDGES; i++) {
        trajectory->graph_edges[ecount][0] = i;
        trajectory->graph_edges[ecount][1] = i + 1;
        ecount++;
    }
    trajectory->graph_edge_count = ecount;
}