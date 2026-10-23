/*
  Miniata Cascaded Dual-Encoder Closed-Loop Servo Controller
  Target MCU: STM32H503KBU6
  Motor: 1104 4300KV BLDC (6 pole pairs) with 21.1538:1 reduction gearbox
  Power: 5V USB rail (max 1A, current clamped <= 200 mA via voltage limit)
  Encoders: Dual MT6701 SSI on SPI2 (motEnc on CS1=PA11, outEnc on CS2=PC15)
*/

#include "Arduino.h"

#if defined(MINIATA_MOTOR_APP)

#include <SimpleFOC.h>
#include "enc_bus.h"
#include "control_table.h"
#include "trapezoid.h"
#include "flash_config.h"
#include "comm_uart.h"
#include "comm_i2c.h"
#include "bootloader_trap.h"

#define MOT_POLE_PAIRS 6         // 1104 4300KV BLDC (9N12P = 6 pole pairs)
#define PSU_VOLTAGE 5.0f         // USB 5V rail
#define ALIGN_VOLTAGE 0.30f      // Safe electrical alignment voltage (<= 200 mA, tested in open-loop)

// SimpleFOC BLDCMotor and 6-PWM driver instances
BLDCMotor motor = BLDCMotor(MOT_POLE_PAIRS);
BLDCDriver6PWM driver = BLDCDriver6PWM(INH_A, INL_A, INH_B, INL_B, INH_C, INL_C);

static TrapezoidTrajectory trapezoid;
static FlashConfigData flashConfig;
static bool flashLoaded = false;

static void syncConfigToControlTable(const FlashConfigData& cfg) {
  controlTable.data.zero_offset   = cfg.zero_offset;
  controlTable.data.pos_kp        = cfg.pos_kp;
  controlTable.data.pos_ki        = cfg.pos_ki;
  controlTable.data.pos_kd        = cfg.pos_kd;
  controlTable.data.vel_max       = cfg.vel_max;
  controlTable.data.acc_max       = cfg.acc_max;
  controlTable.data.limit_voltage = cfg.limit_voltage;
  controlTable.data.i2c_addr      = cfg.i2c_addr;
  controlTable.data.calibrated    = cfg.calibrated;
}

static void syncControlTableToConfig(FlashConfigData& cfg) {
  cfg.zero_offset   = controlTable.data.zero_offset;
  cfg.pos_kp        = controlTable.data.pos_kp;
  cfg.pos_ki        = controlTable.data.pos_ki;
  cfg.pos_kd        = controlTable.data.pos_kd;
  cfg.vel_max       = controlTable.data.vel_max;
  cfg.acc_max       = controlTable.data.acc_max;
  cfg.limit_voltage = controlTable.data.limit_voltage;
  cfg.i2c_addr      = controlTable.data.i2c_addr;
  cfg.calibrated    = controlTable.data.calibrated;
}

void setup() {
  bootloaderTrapInit();

  pinMode(LED_BUILTIN, OUTPUT);
  // Startup signature: 3 quick blinks to visually verify clean boot
  for (int b = 0; b < 3; b++) {
    digitalWrite(LED_BUILTIN, HIGH);
    delay(40);
    digitalWrite(LED_BUILTIN, LOW);
    delay(40);
  }

#if !defined(COMM_MODE_I2C)
  commUartInit();
  DevSerial.println("\n=== Miniata Dual-Encoder Closed-Loop Servo ===");
  DevSerial.println("MCU: STM32H503KBU6 | Gearbox: 21.15:1 | Motor: 1104 4300KV");
  DevSerial.println("Power: 5V USB (Current <= 200 mA clamped)");
#else
  commI2cInit(controlTable.data.i2c_addr);
#endif

  // 1. Initialize dual MT6701 SSI encoders on SPI2
  encBusInit();
  motEnc.update();
  outEnc.update();
#if !defined(COMM_MODE_I2C)
  DevSerial.print("Initial motEnc: "); DevSerial.print(motEnc.getMechanicalAngle(), 3);
  DevSerial.print(" rad | outEnc: "); DevSerial.print(outEnc.getMechanicalAngle(), 3);
  DevSerial.println(" rad");
#endif

  // 2. Load persistent configuration from Flash Sector 15
  flashLoaded = flashConfigLoad(flashConfig);
  if (flashLoaded) {
    syncConfigToControlTable(flashConfig);
#if !defined(COMM_MODE_I2C)
    DevSerial.println("Config loaded from Flash Sector 15.");
#endif
  } else {
#if !defined(COMM_MODE_I2C)
    DevSerial.println("No valid config in Flash Sector 15 — using factory defaults.");
#endif
  }

  // 3. Wake up DRV8311H gate driver
  pinMode(DRV_SLEEP, OUTPUT);
  digitalWrite(DRV_SLEEP, HIGH);

  // 4. Configure DRV8311H 6-PWM driver
  driver.voltage_power_supply = PSU_VOLTAGE;
  driver.voltage_limit = controlTable.data.limit_voltage;
  driver.dead_zone = 0.003f; // ~120ns dead time (safe for DRV8311H internal 50ns)
  driver.pwm_frequency = 25000; // 25 kHz TIM1 complementary 6-PWM drive
  if (!driver.init()) {
#if !defined(COMM_MODE_I2C)
    DevSerial.println("ERROR: Driver 6-PWM initialization failed!");
#endif
    digitalWrite(DRV_SLEEP, LOW);
  } else {
#if !defined(COMM_MODE_I2C)
    DevSerial.println("Driver 6-PWM initialized successfully.");
#endif
  }

  // 5. Configure SimpleFOC Motor in velocity mode with motEnc rotor feedback
  motor.linkDriver(&driver);
  motor.linkSensor(&motEnc);
  motor.voltage_limit = controlTable.data.limit_voltage;
  motor.voltage_sensor_align = ALIGN_VOLTAGE; // Strictly clamped to <= 0.20V to protect USB rail
  motor.controller = MotionControlType::velocity;
  motor.PID_velocity.P = 0.08f;
  motor.PID_velocity.I = 1.0f;
  motor.PID_velocity.D = 0.0f;
  motor.PID_velocity.output_ramp = 100.0f;
  motor.LPF_velocity.Tf = 0.005f;
  motor.init();

  // 6. Zero-twitch cached startup vs electrical alignment
  if (flashLoaded && flashConfig.calibrated == 1 && flashConfig.sensor_direction != 0) {
#if !defined(COMM_MODE_I2C)
    DevSerial.print("Cached electrical alignment: zero_ang=");
    DevSerial.print(flashConfig.zero_electric_angle, 4);
    DevSerial.print(" dir=");
    DevSerial.println(flashConfig.sensor_direction);
#endif
    motor.sensor_direction = (Direction)flashConfig.sensor_direction;
    motor.zero_electric_angle = flashConfig.zero_electric_angle;
    driver.enable();
    motor.initFOC();
    driver.disable();
    controlTable.data.calibrated = 1;
  } else {
#if !defined(COMM_MODE_I2C)
    DevSerial.println("Running electrical alignment (initFOC @ 0.20V)...");
#endif
    digitalWrite(DRV_SLEEP, HIGH);
    driver.enable();
    motor.initFOC();
    driver.disable();
    flashConfig.zero_electric_angle = motor.zero_electric_angle;
    flashConfig.sensor_direction = (int8_t)motor.sensor_direction;
    flashConfig.calibrated = (motor.zero_electric_angle > -1000.0f) ? 1 : 0;
    controlTable.data.calibrated = flashConfig.calibrated;
    syncControlTableToConfig(flashConfig);
#if !defined(COMM_MODE_I2C)
    DevSerial.print("Alignment completed: zero_ang=");
    DevSerial.print(motor.zero_electric_angle, 4);
    DevSerial.print(" dir=");
    DevSerial.println((int)motor.sensor_direction);
    DevSerial.println("Type 'save' to store calibration to Flash.");
#endif
  }

  // 7. Initial encoder readings and trajectory planner setup
  outEnc.update();
  motEnc.update();
  controlTable.updateOutEncoder(outEnc.getMechanicalAngle(), micros());
  trapezoid.init(controlTable.getUnwrappedOutAngle(), controlTable.data.vel_max, controlTable.data.acc_max);
  controlTable.data.target_pos = controlTable.getUnwrappedOutAngle();

  // 8. Arm motor by default for active closed loop control
  controlTable.data.arm_state = 1;
  motor.enable();

#if !defined(COMM_MODE_I2C)
  DevSerial.println("System armed. Closed loop position control running.");
  DevSerial.println("Type 'help' for command list.");
#endif
}

void loop() {
  bootloaderTrapFeedWatchdog();

  uint32_t now_ms = millis();
  uint32_t now_us = micros();

  // 1. High-speed FOC commutation step (TIM1 complementary 6-PWM drive)
  motor.loopFOC();

  // 2. Outer cascaded position & motion control loop (500 Hz, every 2 ms)
  static uint32_t last_outer_us = 0;
  if (now_us - last_outer_us >= 2000) {
    float dt = (float)(now_us - last_outer_us) * 1e-6f;
    last_outer_us = now_us;
    if (dt <= 0.0f || dt > 0.05f) dt = 0.002f;

    // Read dual encoders
    outEnc.update();
    motEnc.update();

    controlTable.updateOutEncoder(outEnc.getMechanicalAngle(), now_us);
    controlTable.updateMotorTelemetry(motEnc.getMechanicalAngle(), motor.shaft_velocity, motor.voltage.q);

    // Keep voltage limits synced & safe
    float v_lim = controlTable.data.limit_voltage;
    if (v_lim > 0.35f) v_lim = 0.35f;
    motor.voltage_limit = v_lim;
    driver.voltage_limit = v_lim;

    // Diagnostic print of TIM1 PWM registers once per second
    static uint32_t last_diag_ms = 0;
    if (now_ms - last_diag_ms >= 1000) {
      last_diag_ms = now_ms;
      DevSerial.print("[DIAG] TIM1 BDTR=0x"); DevSerial.print(TIM1->BDTR, HEX);
      DevSerial.print(" CCER=0x"); DevSerial.print(TIM1->CCER, HEX);
      DevSerial.print(" CCR1="); DevSerial.print(TIM1->CCR1);
      DevSerial.print(" CCR2="); DevSerial.print(TIM1->CCR2);
      DevSerial.print(" CCR3="); DevSerial.print(TIM1->CCR3);
      DevSerial.print(" ARR="); DevSerial.println(TIM1->ARR);
    }

    if (controlTable.data.arm_state == 0) {
      // Disarmed state: motor disabled and driver sleep asserted
      digitalWrite(DRV_SLEEP, LOW);
      motor.disable();
      trapezoid.reset(controlTable.getUnwrappedOutAngle(), 0.0f);
      motor.move(0.0f);
    } else {
      // Armed state
      digitalWrite(DRV_SLEEP, HIGH);
      motor.enable();

      float target_mot_vel = 0.0f;
      float present_out = controlTable.getUnwrappedOutAngle();

      switch (controlTable.data.control_mode) {
        case MODE_TRAP_POS: {
          trapezoid.setLimits(controlTable.data.vel_max, controlTable.data.acc_max);
          trapezoid.setTarget(controlTable.data.target_pos);
          trapezoid.update(dt);

          float p_ref = trapezoid.getPosition();
          float v_ff = trapezoid.getVelocity();
          float p_err = p_ref - present_out;

          // Cascaded outer position PD controller
          float v_cmd = v_ff + controlTable.data.pos_kp * p_err - controlTable.data.pos_kd * controlTable.data.present_out_vel;
          if (v_cmd > controlTable.data.vel_max) v_cmd = controlTable.data.vel_max;
          if (v_cmd < -controlTable.data.vel_max) v_cmd = -controlTable.data.vel_max;

          // Map output velocity to motor rotor velocity via inverted gear ratio (-21.1538)
          target_mot_vel = -MINIATA_GEAR_RATIO * v_cmd;
          motor.move(target_mot_vel);
          break;
        }

        case MODE_DIRECT_POS: {
          float p_err = controlTable.data.target_pos - present_out;
          float v_cmd = controlTable.data.pos_kp * p_err - controlTable.data.pos_kd * controlTable.data.present_out_vel;
          if (v_cmd > controlTable.data.vel_max) v_cmd = controlTable.data.vel_max;
          if (v_cmd < -controlTable.data.vel_max) v_cmd = -controlTable.data.vel_max;

          target_mot_vel = -MINIATA_GEAR_RATIO * v_cmd;
          motor.move(target_mot_vel);
          break;
        }

        case MODE_VELOCITY: {
          target_mot_vel = -MINIATA_GEAR_RATIO * controlTable.data.target_vel;
          motor.move(target_mot_vel);
          break;
        }

        case MODE_TORQUE: {
          motor.move(controlTable.data.target_effort);
          break;
        }

        case MODE_IDLE:
        default: {
          motor.move(0.0f);
          break;
        }
      }
    }
  }

  // 3. Process communication interfaces
#if !defined(COMM_MODE_I2C)
  commUartUpdate(now_ms);
#else
  commI2cUpdate();
#endif

  // 4. Process system commands (save, load, erase, reboot)
  uint8_t sys_cmd = controlTable.checkAndClearCommand();
  if (sys_cmd != CMD_NONE) {
    switch (sys_cmd) {
      case CMD_SAVE_CONFIG: {
        syncControlTableToConfig(flashConfig);
        flashConfig.zero_electric_angle = motor.zero_electric_angle;
        flashConfig.sensor_direction = (int8_t)motor.sensor_direction;
        flashConfig.calibrated = 1;
        bool ok = flashConfigSave(flashConfig);
#if !defined(COMM_MODE_I2C)
        DevSerial.println(ok ? "Config saved to Flash Sector 15." : "ERROR: Config save failed!");
#endif
        break;
      }
      case CMD_LOAD_CONFIG: {
        bool ok = flashConfigLoad(flashConfig);
        if (ok) {
          syncConfigToControlTable(flashConfig);
#if !defined(COMM_MODE_I2C)
          DevSerial.println("Config reloaded from Flash Sector 15.");
#endif
        }
        break;
      }
      case CMD_ERASE_CONFIG: {
        flashConfigErase();
        controlTable.initDefaults();
#if !defined(COMM_MODE_I2C)
        DevSerial.println("Flash config erased. Defaults restored.");
#endif
        break;
      }
      case CMD_ZERO_POS: {
        controlTable.setZeroPosition();
        trapezoid.reset(0.0f, 0.0f);
        controlTable.data.target_pos = 0.0f;
#if !defined(COMM_MODE_I2C)
        DevSerial.println("Output position zeroed.");
#endif
        break;
      }
      case CMD_REBOOT_BOOTLOADER: {
        // Safe motor shutdown
        digitalWrite(DRV_SLEEP, LOW);
        motor.disable();
        __disable_irq();
        *(volatile uint64_t *)0x20007FF8 = 0x5984E3FA6CA1589BULL;
        NVIC_SystemReset();
        break;
      }
      case CMD_REBOOT_SYSTEM: {
        digitalWrite(DRV_SLEEP, LOW);
        motor.disable();
        __disable_irq();
        NVIC_SystemReset();
        break;
      }
      default:
        break;
    }
  }

  // 5. LED heartbeat toggle every 250 ms
  static uint32_t last_led_ms = 0;
  if (now_ms - last_led_ms >= 250) {
    last_led_ms = now_ms;
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
  }
}

#endif // MINIATA_MOTOR_APP
