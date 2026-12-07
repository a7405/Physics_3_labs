#pragma once
#include <SFML/Graphics.hpp>
#include <vector>

// ===== Глобальные настраиваемые параметры =====
extern float PROJ_SPEED;
extern float RESTITUTION;
extern float FAST_FREQ;

#define BASE_FREQ 60.0f
#define GRAVITY 400.0f
#define W 1100
#define H 720
#define WALL_THICK 15.0f

// ===== Типы объектов =====
extern int TYPE_STATIC;
extern int TYPE_NORMAL;
extern int TYPE_FAST;

struct RectObj {
  float x, y;
  float w, h;
  float vx, vy;
  float mass;
  float invMass;
  int type;
  sf::Color color;
};

bool check_overlap(RectObj& a, RectObj& b);
void resolve_collision(RectObj& a, RectObj& b);
bool swept_aabb(RectObj& moving, RectObj& target, float dt, float& outTime,
                float& nx, float& ny);

void step_discrete(std::vector<RectObj>& objs, float dt);

void step_ccd(std::vector<RectObj>& objs, float dt);

// аккумулятор + подшаги для быстрых
int step_multi_rate(std::vector<RectObj>& objs, float dt60, float& accum);

void step_all_240(std::vector<RectObj>& objs, float dt60);
