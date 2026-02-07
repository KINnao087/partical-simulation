#include "raylib.h"

#include <vector>
#include <algorithm>
#include <cmath>
#include <iostream>

#include "tools/randnum.h"
#include "tools/graph.h"

const int WIDTH = 800;
const int HIGHT = 450;
const int PARTICALS_COUNT = 5000;

const int PARTICALS_RADIUD_MIN = 1;
const int PARTICALS_RADIUD_MAX = 2;

const int FPS = 60;
const float G = 9.8 / 60;
const float RESTITUTION = 0.9;

const int BLOCK_SIZE = 50;
const int R_BLOCK_COUNT = (WIDTH + BLOCK_SIZE - 1) / BLOCK_SIZE + 1;
const int C_BLOCK_COUNT = (HIGHT + BLOCK_SIZE - 1) / BLOCK_SIZE + 1;

struct Partical {
    float x, y;
    float vx, vy;
    float radius;
    float dm;
};
using BlockMap = std::vector<std::vector< std::vector<Partical*> >>;

std::pair<int, int> getBlockId(float x, float y) {
    return { int(x / BLOCK_SIZE), int(y / BLOCK_SIZE) };
}
void insertToBlock(Partical* p, BlockMap& grid) {
    auto [minx, miny] = getBlockId(p->x - p->radius, p->y - p->radius);
    auto [maxx, maxy] = getBlockId(p->x + p->radius, p->y + p->radius);
    for (int i = minx; i <= maxx; i++) {
        for (int j = miny; j <= maxy; j++) {
            grid[i][j].emplace_back(p);
        }
    }
}

void initParticals(std::vector<Partical>& ps, BlockMap& grid) {
    for (auto& e : ps) {
        e.x = getRandInt(0, WIDTH);
        e.y = getRandInt(0, HIGHT);
        e.radius = getRandInt(PARTICALS_RADIUD_MIN, PARTICALS_RADIUD_MAX);
        e.vx = 1.0 * getRandInt(-5, 5);
        e.vy = 1.0 * getRandInt(-5, 5);
        e.dm = 1;

        insertToBlock(&e, grid);
    }
}

void drawPartical(Partical* p) {
    DrawCircle(p->x, p->y, p->radius, WHITE);
}

void drawParticals(std::vector<Partical>& ps) {
    for (auto& e : ps) 
        drawPartical(&e);
}


static inline float dot(float ax,float ay,float bx,float by){
    return ax*bx + ay*by;
}
void elasticCollision(Partical* a, Partical* b, float restitution) {
    if (!a || !b) return;

    float dx = b->x - a->x;
    float dy = b->y - a->y;
    float dist2 = dx*dx + dy*dy;

    float rr = a->radius + b->radius;
    if (dist2 > rr*rr) return;
    if (dist2 < 1e-12f) return;

    float invLen = 1.0f / std::sqrt(dist2);
    float nx = dx * invLen;
    float ny = dy * invLen;

    float rvx = b->vx - a->vx;
    float rvy = b->vy - a->vy;

    float vn = dot(rvx, rvy, nx, ny);
    if (vn >= 0.0f) return;

    float m1 = a->dm * PI * a->radius * a->radius;
    float m2 = b->dm * PI * b->radius * b->radius;

    float invM1 = (m1 > 1e-12f) ? 1.0f / m1 : 0.0f;
    float invM2 = (m2 > 1e-12f) ? 1.0f / m2 : 0.0f;
    float denom = invM1 + invM2;
    if (denom <= 0.0f) return;

    float j = -(2.0f) * vn / denom;

    a->vx -= j * invM1 * nx * restitution;
    a->vy -= j * invM1 * ny * restitution;

    b->vx += j * invM2 * nx * restitution;
    b->vy += j * invM2 * ny * restitution;
}
// update partical collision with wall
void updatePartical(Partical* p, int w_hight, int w_width, float restitution) {
    p->x += p->vx;
    p->y += p->vy;
    if (p->x + p->radius >= w_width || p->x - p->radius <= 0) 
    {
        p->x = std::max(p->radius, p->x);
        p->x = std::min(w_width - p->radius, p->x);
        p->vx = -p->vx * restitution;
    }
    if (p->y + p->radius >= w_hight || p->y - p->radius <= 0) 
    {
        p->y = std::max(p->radius, p->y);
        p->y = std::min(w_hight - p->radius, p->y);
        p->vy = -p->vy * restitution;
    }
}
void updateParticals(std::vector<Partical>& ps, BlockMap& grid, int h, int w, float restitution) {
    for (auto& e : ps) {
        updatePartical(&e, h, w, restitution);
        e.vy += G;
    }
}


// update partical collision with other particals
void updatePartical2(Partical* a, Partical* b) {
    if (!CheckCollisionCircles(Vector2(a->x, a->y), a->radius, Vector2(b->x, b->y), b->radius)) return;

    Vector2 pa = Vector2(a->x, a->y);
    Vector2 pb = Vector2(b->x, b->y);

    float d = (a->radius + b->radius - dist(pa, pb)) / 2;

    Vector2 npa = moveAlong(pa, Vector2(pa.x - pb.x, pa.y - pb.y), d);
    Vector2 npb = moveAlong(pb, Vector2(pb.x - pa.x, pb.y - pa.y), d);

    a->x = npa.x;
    a->y = npa.y;

    b->x = npb.x;
    b->y = npb.y;
}


void updateParticals2(std::vector<Partical>& ps, BlockMap& grid, float restitution) {
    int n =  ps.size();
    for (auto& e : ps) {
        auto[ix, iy] = getBlockId(e.x, e.y);
        for (auto& w : grid[ix][iy]) {
            if (&e == w) continue;
            updatePartical2(&e, w);
            elasticCollision(&e, w, restitution);
        }
    }
}

void updateGrid(std::vector<Partical>& ps, BlockMap& grid) {
    for (auto& e : grid) for (auto& b : e) b.clear();
        
    for (auto& e : ps) {
        insertToBlock(&e, grid);
    }
}


int main(void)
{
    InitWindow(WIDTH, HIGHT, "partical_simulation");

    Partical partical(50, 50, 3, 5, 5);
    //std::vector<std::vector<int>> a(10, std::vector<int>(20));
    std::vector<Partical> particals(PARTICALS_COUNT);
    BlockMap grid(R_BLOCK_COUNT, std::vector<std::vector<Partical*>>(C_BLOCK_COUNT));

    //std::cout << "phase 1" << std::endl;
    initParticals(particals, grid);

    SetTargetFPS(FPS);
    while (!WindowShouldClose())
    {
        BeginDrawing();

            DrawFPS(0, 0);
            ClearBackground(BLACK);
            drawParticals(particals);
            updateParticals(particals, grid, HIGHT, WIDTH, RESTITUTION);
            updateParticals2(particals, grid, RESTITUTION);
            updateGrid(particals, grid);
        EndDrawing();
    }

    CloseWindow();

    return 0;
}