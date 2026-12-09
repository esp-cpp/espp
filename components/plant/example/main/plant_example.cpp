#include <algorithm>
#include <chrono>
#include <cmath>
#include <thread>

#include "logger.hpp"
#include "pid.hpp"
#include "plant.hpp"

using namespace std::chrono_literals;

extern "C" void app_main(void) {
  espp::Logger logger({.tag = "Plant example", .level = espp::Logger::Verbosity::INFO});
  logger.info("Starting plant example");

  {
    //! [plant example]
    // a brushed DC motor (volts in, rad/s out) behind a 12 V driver, with a
    // 2 ms transport delay and a noisy, quantized speed measurement
    espp::Plant motor({
        .model = espp::Plant::Model::dc_motor(/*inertia*/ 0.01f, /*damping*/ 0.1f,
                                              /*motor_constant*/ 0.01f, /*resistance*/ 1.0f,
                                              /*inductance*/ 0.5f),
        .effects = {.input_min = -12.0f,
                    .input_max = 12.0f,
                    .delay = 0.002f,
                    .noise = 0.002f,
                    .quantization = 0.001f},
    });
    // a PID speed loop, stepped with the same dt as the plant (no wall clock:
    // the simulation runs as fast as it can and gives the same result every time)
    // (PI only: a derivative term would amplify the measurement noise)
    espp::Pid pid({.kp = 50.0f,
                   .ki = 150.0f,
                   .kd = 0.0f,
                   .integrator_min = -12.0f,
                   .integrator_max = 12.0f,
                   .output_min = -12.0f,
                   .output_max = 12.0f});
    const float dt = 0.001f;     // 1 kHz control loop
    const float setpoint = 0.5f; // rad/s (about 5 V at steady state)
    float speed = 0.0f;
    fmt::print("% time (s), setpoint (rad/s), speed (rad/s), voltage (V)\n");
    for (int i = 0; i <= 3000; i++) {
      // a 1 V load disturbance from t = 2 s, which the loop rejects
      const float disturbance = i >= 2000 ? -1.0f : 0.0f;
      const float volts = pid.update(setpoint - speed, i == 0 ? 0.0f : dt);
      speed = motor.step(volts, dt, disturbance);
      if (i % 50 == 0)
        fmt::print("{:.3f}, {:.3f}, {:.4f}, {:.3f}\n", motor.time(), setpoint, speed, volts);
    }
    //! [plant example]
    logger.info("final speed {:.4f} rad/s (setpoint {:.1f})", motor.output(), setpoint);
  }

  {
    // a plant from a transfer function: a second-order step response
    const float num[] = {1.5f * 3.5f * 3.5f};
    const float den[] = {1.0f, 2.0f * 0.3f * 3.5f, 3.5f * 3.5f};
    espp::Plant second_order({.model = espp::Plant::Model::transfer_function(num, den)});
    float peak = 0.0f;
    for (int i = 0; i < 1000; i++)
      peak = std::max(peak, second_order.step(1.0f, 0.01f));
    logger.info("second-order step: peak {:.3f}, final {:.3f} (gain 1.5, zeta 0.3: "
                "37% overshoot)",
                peak, second_order.output());
  }

  logger.info("Plant example complete!");
  while (true) {
    std::this_thread::sleep_for(1s);
  }
}
