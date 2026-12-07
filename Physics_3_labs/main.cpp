#include <SFML/Graphics.hpp>
#include <cmath>
#include <iostream>
#include <string>
#include <vector>

#include "physics.h"

// ===== Сцена =====
void init_scene(std::vector<RectObj>& objs) {
  objs.clear();

  objs.push_back({W / 2.0f, H - 20.0f, W, 40, 0, 0, 0, 0, TYPE_STATIC,
                  sf::Color(50, 50, 50)});
  // тонкая стенка
  objs.push_back({950.0f, 260.0f, WALL_THICK, 360, 0, 0, 0, 0, TYPE_STATIC,
                  sf::Color(220, 60, 140)});
  // стопка
  for (int i = 0; i < 6; i++) {
    objs.push_back({750.0f, H - 40.0f - 12.0f - i * 40.0f, 50.0f, 20.0f, 0, 0,
                    2.0f, 0.5f, TYPE_NORMAL, sf::Color(80, 200, 220)});
  }
}

int main() {
  sf::RenderWindow window(sf::VideoMode(W, H), "Lab 3 Mechanics");
  window.setFramerateLimit(60);

  sf::Font font;
  font.loadFromFile("C:/Windows/Fonts/cambria.ttc");

  std::vector<RectObj> objects;
  init_scene(objects);

  int mode = 2;
  bool paused = false;
  bool next_frame = false;
  float dt60 = 1.0f / BASE_FREQ;
  float accum = 0.0f;
  float time_history[60] = {0};
  int time_idx = 0;
  int sub_steps = 1;
  int proj_start = 0;
  std::string mode_str = "";
  std::string stat_str = "Runing";

  sf::Clock loop_clock;

  while (window.isOpen()) {
    sf::Event event;
    while (window.pollEvent(event)) {
      if (event.type == sf::Event::Closed) window.close();
      if (event.type == sf::Event::KeyPressed) {
        switch (event.key.code) {
          case (sf::Keyboard::Num1):
            mode = 1;
            init_scene(objects);
            break;
          case (sf::Keyboard::Num2):
            mode = 2;
            init_scene(objects);
            break;
          case (sf::Keyboard::Num3):
            mode = 3;
            accum = 0;
            init_scene(objects);
            break;
          case (sf::Keyboard::Num4):
            mode = 4;
            init_scene(objects);
            break;
          case (sf::Keyboard::R):
            proj_start = 0;
            accum = 0;
            init_scene(objects);
            break;
          case (sf::Keyboard::P):
            paused = !paused;
            break;
          case (sf::Keyboard::N):
            next_frame = true;
            break;
          case (sf::Keyboard::Space):
            objects.push_back({100.0f, 120.0f + proj_start++ * 30, 12.0f, 12.0f,
                               PROJ_SPEED, 0.0f, 0.5f, 2.0f, TYPE_FAST,
                               sf::Color(255, 255, 255)});
            if (proj_start == 10) {
              proj_start = 0;
            }
            break;
        }
      }
    }

    if (!paused || next_frame) {
      next_frame = false;
      sf::Clock step_timer;
      if (mode == 1) {
        sub_steps = 1;
        step_discrete(objects, dt60);
      } else if (mode == 2) {
        sub_steps = 1;
        step_ccd(objects, dt60);
      } else if (mode == 3) {
        sub_steps = step_multi_rate(objects, dt60, accum);
      } else if (mode == 4) {
        sub_steps = std::round(FAST_FREQ / BASE_FREQ);
        step_all_240(objects, dt60);
      }

      time_history[time_idx] =
          step_timer.getElapsedTime().asMicroseconds() / 1000.0f;
      time_idx = (time_idx + 1) % 60;
    }
    float sum_time = 0;
    for (int i = 0; i < 60; i++) sum_time += time_history[i];
    float avg_time = sum_time / 60.0f;

    // ============================================= Отрисовка

    window.clear(sf::Color(0, 0, 0));

    for (int i = 0; i < objects.size(); i++) {
      sf::RectangleShape shape(sf::Vector2f(objects[i].w, objects[i].h));
      shape.setPosition(objects[i].x - objects[i].w / 2,
                        objects[i].y - objects[i].h / 2);
      shape.setFillColor(objects[i].color);
      window.draw(shape);
    }

    switch (mode) {
      case 1:
        mode_str = "Discrete 60";
        break;
      case 2:
        mode_str = "CCD";
        break;
      case 3:
        mode_str = "Multi Rate";
        break;
      case 4:
        mode_str = "All in 240";
        break;
      default:
        mode_str = "unknown mode";
    }
    if (paused) stat_str = "Pause";

    std::string line1 =
        "Change mode keys : 1-4 ; Current mode - " + mode_str + " (" +
        stat_str + ") ;    P - Pause    N - Step    R - Reset    SPACE - Fire";
    std::string line2 = "Delta step time: " + std::to_string(avg_time) +
                        " ms ; Fast sub-steps: " + std::to_string(sub_steps);
    std::string line3 = "v=" + std::to_string((int)PROJ_SPEED) +
                        " px/s ; wall=" + std::to_string((int)WALL_THICK) +
                        " px ; e=" + std::to_string(RESTITUTION) +
                        " ; FastFreq=" + std::to_string((int)FAST_FREQ) + " Hz";

    sf::Text text1(line1, font, 16);
    text1.setPosition(30, 28);
    text1.setFillColor(sf::Color::White);
    sf::Text text2(line2, font, 16);
    text2.setPosition(30, 50);
    text2.setFillColor(sf::Color::White);
    sf::Text text3(line3, font, 16);
    text3.setPosition(30, 72);
    text3.setFillColor(sf::Color::White);

    window.draw(text1);
    window.draw(text2);
    window.draw(text3);

    window.display();
  }

  return 0;
}
