#include "physics.h"

#include <algorithm>
#include <cmath>

// ===== Магические числа, но не магические числа =====
float PROJ_SPEED = 2000.0f;
float RESTITUTION = 0.85f;
float FAST_FREQ = 240.0f;

int TYPE_STATIC = 0;
int TYPE_NORMAL = 1;
int TYPE_FAST = 2;

bool check_overlap(RectObj& a, RectObj& b) {
  float a_left = a.x - a.w / 2;
  float a_right = a.x + a.w / 2;
  float a_top = a.y - a.h / 2;
  float a_bottom = a.y + a.h / 2;

  float b_left = b.x - b.w / 2;
  float b_right = b.x + b.w / 2;
  float b_top = b.y - b.h / 2;
  float b_bottom = b.y + b.h / 2;

  return (a_left < b_right && a_right > b_left && a_top < b_bottom &&
          a_bottom > b_top);
}

// Проверка колизии, изменение импульса и положения
void resolve_collision(RectObj& a, RectObj& b) {
  float dx = a.x - b.x;
  float px = (a.w + b.w) / 2.0f - std::abs(dx);
  if (px <= 0) return;

  float dy = a.y - b.y;
  float py = (a.h + b.h) / 2.0f - std::abs(dy);
  if (py <= 0) return;

  float nx = 0, ny = 0, penetration = 0;
  if (px < py) {
    if (dx > 0)
      nx = 1;
    else
      nx = -1;
    penetration = px;
  } else {
    if (dy > 0)
      ny = 1;
    else
      ny = -1;
    penetration = py;
  }

  float totalInvMass = a.invMass + b.invMass;
  if (totalInvMass == 0) return;

  float corr = std::max(penetration - 0.05f, 0.0f) / totalInvMass * 0.8f;
  a.x += nx * corr * a.invMass;
  a.y += ny * corr * a.invMass;
  b.x -= nx * corr * b.invMass;
  b.y -= ny * corr * b.invMass;

  float rvx = a.vx - b.vx;
  float rvy = a.vy - b.vy;
  float velAlongNormal = rvx * nx + rvy * ny;

  if (velAlongNormal > 0) return;

  float e = RESTITUTION;
  if (std::abs(velAlongNormal) < 25.0f) e = 0.0f;

  float j = -(1.0f + e) * velAlongNormal / totalInvMass;

  a.vx += j * nx * a.invMass;
  a.vy += j * ny * a.invMass;
  b.vx -= j * nx * b.invMass;
  b.vy -= j * ny * b.invMass;
}

// Поиск момента столкновения внутри шага CCD
bool swept_aabb(RectObj& moving, RectObj& target, float dt, float& outTime,
                float& nx, float& ny) {
  float rvx = (moving.vx - target.vx) * dt;
  float rvy = (moving.vy - target.vy) * dt;

  float minX = (target.x - target.w / 2) - moving.w / 2;
  float maxX = (target.x + target.w / 2) + moving.w / 2;
  float minY = (target.y - target.h / 2) - moving.h / 2;
  float maxY = (target.y + target.h / 2) + moving.h / 2;

  float txEntry, txExit, tyEntry, tyExit;

  if (rvx == 0.0f) {
    if (moving.x <= minX || moving.x >= maxX) return false;
    txEntry = -999999.0f;
    txExit = 999999.0f;
  } else {
    txEntry = std::min((minX - moving.x) / rvx, (maxX - moving.x) / rvx);
    txExit = std::max((minX - moving.x) / rvx, (maxX - moving.x) / rvx);
  }

  if (rvy == 0.0f) {
    if (moving.y <= minY || moving.y >= maxY) return false;
    tyEntry = -999999.0f;
    tyExit = 999999.0f;
  } else {
    tyEntry = std::min((minY - moving.y) / rvy, (maxY - moving.y) / rvy);
    tyExit = std::max((minY - moving.y) / rvy, (maxY - moving.y) / rvy);
  }

  float tEntry = std::max(txEntry, tyEntry);
  float tExit = std::min(txExit, tyExit);

  if (tEntry > tExit || tExit < 0.0f || tEntry < 0.0f || tEntry > 1.0f) {
    return false;
  }

  if (txEntry > tyEntry) {
    if (rvx > 0)
      nx = -1;
    else
      nx = 1;
    ny = 0;
  } else {
    nx = 0;
    if (rvy > 0)
      ny = -1;
    else
      ny = 1;
  }

  outTime = tEntry * dt;
  return true;
}

// ============================================= 60 Гц
void step_discrete(std::vector<RectObj>& objs, float dt) {
  for (int i = 0; i < objs.size(); i++) {
    if (objs[i].type != TYPE_STATIC) {
      if (objs[i].type == TYPE_NORMAL) objs[i].vy += GRAVITY * dt;
      objs[i].x += objs[i].vx * dt;
      objs[i].y += objs[i].vy * dt;
    }
  }

  for (int i = 0; i < objs.size(); i++) {
    for (int j = i + 1; j < objs.size(); j++) {
      if (objs[i].type == TYPE_STATIC && objs[j].type == TYPE_STATIC) continue;
      if (check_overlap(objs[i], objs[j])) {
        resolve_collision(objs[i], objs[j]);
      }
    }
  }
}

// ============================================= CCD
void step_ccd(std::vector<RectObj>& objs, float dt) {
  for (int i = 0; i < objs.size(); i++) {
    if (objs[i].type == TYPE_FAST) {
      float rem_dt = dt;
      for (int bounce = 0; bounce < 3; bounce++) {
        float best_t = rem_dt;
        int hit_idx = -1;
        float hitNx = 0, hitNy = 0;

        for (int j = 0; j < objs.size(); j++) {
          if (i == j) continue;
          float tc = 0, nx = 0, ny = 0;
          if (swept_aabb(objs[i], objs[j], rem_dt, tc, nx, ny)) {
            if (tc < best_t) {
              best_t = tc;
              hit_idx = j;
              hitNx = nx;
              hitNy = ny;
            }
          }
        }

        objs[i].x += objs[i].vx * best_t;
        objs[i].y += objs[i].vy * best_t;
        rem_dt -= best_t;

        if (hit_idx != -1) {
          float totalInv = objs[i].invMass + objs[hit_idx].invMass;
          float vn = (objs[i].vx - objs[hit_idx].vx) * hitNx +
                     (objs[i].vy - objs[hit_idx].vy) * hitNy;
          if (vn < 0) {
            float jImp = -(1.0f + RESTITUTION) * vn / totalInv;
            objs[i].vx += jImp * hitNx * objs[i].invMass;
            objs[i].vy += jImp * hitNy * objs[i].invMass;
            objs[hit_idx].vx -= jImp * hitNx * objs[hit_idx].invMass;
            objs[hit_idx].vy -= jImp * hitNy * objs[hit_idx].invMass;
          }
        } else {
          break;
        }
      }
    }
  }

  for (int i = 0; i < objs.size(); i++) {
    if (objs[i].type == TYPE_NORMAL) {
      objs[i].vy += GRAVITY * dt;
      objs[i].x += objs[i].vx * dt;
      objs[i].y += objs[i].vy * dt;
    }
  }

  for (int i = 0; i < objs.size(); i++) {
    for (int j = i + 1; j < objs.size(); j++) {
      if (objs[i].type == TYPE_STATIC && objs[j].type == TYPE_STATIC) continue;
      if (objs[i].type == TYPE_FAST || objs[j].type == TYPE_FAST) continue;
      if (check_overlap(objs[i], objs[j])) {
        resolve_collision(objs[i], objs[j]);
      }
    }
  }
}

// ============================================= Multi Rate (аккумулятор + подшаги 240 Гц)
int step_multi_rate(std::vector<RectObj>& objs, float dt60, float& accum) {
  float dtFast = 1.0f / FAST_FREQ;
  accum += dt60;
  int steps = 0;

  while (accum >= dtFast) {
    // быстрые объекты двигаются мелким шагом
    for (int i = 0; i < objs.size(); i++) {
      if (objs[i].type == TYPE_FAST) {
        objs[i].x += objs[i].vx * dtFast;
        objs[i].y += objs[i].vy * dtFast;
      }
    }
    for (int i = 0; i < objs.size(); i++) {
      if (objs[i].type != TYPE_FAST) continue;
      for (int j = 0; j < objs.size(); j++) {
        if (i != j && check_overlap(objs[i], objs[j])) {
          resolve_collision(objs[i], objs[j]);
        }
      }
    }
    accum -= dtFast;
    steps++;
  }

  // обычные объекты — один шаг на кадр
  for (int i = 0; i < objs.size(); i++) {
    if (objs[i].type == TYPE_NORMAL) {
      objs[i].vy += GRAVITY * dt60;
      objs[i].x += objs[i].vx * dt60;
      objs[i].y += objs[i].vy * dt60;
    }
  }
  for (int i = 0; i < objs.size(); i++) {
    for (int j = i + 1; j < objs.size(); j++) {
      if (objs[i].type == TYPE_FAST || objs[j].type == TYPE_FAST) continue;
      if (objs[i].type == TYPE_STATIC && objs[j].type == TYPE_STATIC) continue;
      if (check_overlap(objs[i], objs[j])) {
        resolve_collision(objs[i], objs[j]);
      }
    }
  }
  return steps;
}

// ============================================= Всё на частоте 240 Гц
void step_all_240(std::vector<RectObj>& objs, float dt60) {
  float dtFast = 1.0f / FAST_FREQ;
  int steps = std::round(FAST_FREQ / BASE_FREQ);
  for (int s = 0; s < steps; s++) {
    step_discrete(objs, dtFast);
  }
}
