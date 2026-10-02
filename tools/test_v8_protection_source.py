"""Source integration guards, no serial/network/MCU access."""
from pathlib import Path
import re
import unittest

ROOT = Path(__file__).resolve().parents[1]


class IntegrationTest(unittest.TestCase):
    def test_off_cycle_is_fixed_single_motor_with_five_second_gaps(self):
        config = (ROOT / '2026_Capstone/Inc/app_config.h').read_text(encoding='utf-8')
        for name, value in {
            'MOTOR_OFF_CYCLE_MODE': 0, 'MOTOR_OFF_CYCLE_DUTY': 0.40,
            'MOTOR_OFF_CYCLE_PULSE_MS': 200,
            'MOTOR_OFF_CYCLE_COAST_MS': 5000, 'MOTOR_OFF_CYCLE_MOTOR_GAP_MS': 5000,
            'MOTOR_OFF_CYCLE_RECOVERY_MS': 1000,
        }.items():
            with self.subTest(setting=name):
                match = re.search(r'^#define\s+'+name+r'\s+([0-9.]+)[fU]?\s*$', config, re.M)
                self.assertIsNotNone(match)
                self.assertEqual(float(match[1]), value)
        driver = (ROOT / '2026_Capstone/Src/motor.c').read_text(encoding='utf-8')
        pulse = driver.split('bool MotorDriver_StartOffCyclePulseMs(', 1)[1].split('\nbool ', 1)[0]
        self.assertIn('MotorDriver_GetOffCycleRestRemainingMs() != 0U', pulse)
        self.assertIn('off_cycle_pulse_start_ms = now', pulse)
        self.assertNotIn('for (', pulse)  # Exactly one MotorId, never a four-motor mask.
        heartbeat = driver.split('bool MotorDriver_OffCycleHeartbeat(', 1)[1].split('\nuint32_t ', 1)[0]
        self.assertNotIn('off_cycle_pulse_start_ms =', heartbeat)  # Cannot extend 200 ms deadline.
        self.assertIn('remaining_ms == 0U || remaining_ms > MOTOR_OFF_CYCLE_PULSE_MS', pulse)
        self.assertIn('(uint32_t)(now_ms-off_cycle_pulse_start_ms) >= off_cycle_pulse_duration_ms', driver)
        self.assertIn('off_cycle_wait_ms = off_cycle_positive ? MOTOR_OFF_CYCLE_COAST_MS : MOTOR_OFF_CYCLE_MOTOR_GAP_MS', driver)

    def test_off_cycle_needs_new_boot_default_then_explicit_off_and_latched_stop(self):
        diag = (ROOT / '2026_Capstone/Src/commissioning.c').read_text(encoding='utf-8')
        task = diag.split('static void Diag_OffCycleTask(void)', 1)[1].split('\nstatic ', 1)[0]
        self.assertIn('off_cycle_inhibit && !Commissioning_IsOffCycleActive()', task)
        self.assertIn('!off_cycle_boot_default_seen || !off_selected', task)
        self.assertIn('command.autonomy_protocol && command.active_override_valid && !command.active_enabled', task)
        self.assertIn('g_off_cycle.calibration_id != g_imu_shadow.calibration_id', task)
        self.assertIn('web_allow_start = true;', task)
        self.assertNotIn('BodyPd_Step', task)  # Not a gain or ON PD change.
        stop = diag.split('static void Diag_OffCycleStop(', 1)[1].split('\nstatic ', 1)[0]
        self.assertLess(stop.index('MotorDriver_DisableAll();'), stop.index('DebugLog_Printf('))
        self.assertIn('if (!handoff) { off_cycle_inhibit = true; }', stop)
        self.assertIn('web_loss_distinguishable=0', diag)
        uart = (ROOT / '2026_Capstone/Src/uno_uart.c').read_text(encoding='utf-8')
        self.assertIn('decoded.active_enabled || !decoded.autonomy_protocol || !decoded.active_override_valid || gateway_reboot', uart)

    def test_off_cycle_pause_never_renews_hard_stopped_owner(self):
        driver = (ROOT / '2026_Capstone/Src/motor.c').read_text(encoding='utf-8')
        safety = driver.split('void MotorDriver_ResponseSafetyTick(', 1)[1].split('\nbool ', 1)[0]
        age = safety.split('(uint32_t)(now_ms-off_cycle_command_ms) > ACTIVE_COMMAND_TIMEOUT_MS)', 1)[1].split('if (off_cycle_window_active && off_cycle_pulse_active', 1)[0]
        self.assertIn('off_cycle_recovery_pending = false;', age)
        self.assertIn('MotorDriver_CoastOutputs(MOTOR_WEB_PULSE_STALE)', age)
        self.assertNotIn('off_cycle_window_active = true', age)
        resume = driver.split('bool MotorDriver_ResumeOffCycle(', 1)[1].split('\nbool ', 1)[0]
        self.assertIn('!MotorDriver_OffCycleBodyFresh(now)', resume)
        self.assertIn('off_cycle_stop != MOTOR_FEEDBACK_COMMAND_PAUSE', resume)
        self.assertIn('(uint32_t)(now-off_cycle_recovery_since_ms) < MOTOR_OFF_CYCLE_RECOVERY_MS', resume)
        self.assertIn('MotorDriver_GetOffCycleRestRemainingMs() != 0U', resume)
        self.assertNotIn('GPIO_PIN_SET', resume)
        self.assertNotIn('Fault_Clear', resume)
        self.assertNotIn('off_cycle_window_active = true', resume)

    def test_off_cycle_resumes_remaining_dose_with_separate_output_diagnostics(self):
        diag = (ROOT / '2026_Capstone/Src/commissioning.c').read_text(encoding='utf-8')
        task = diag.split('static void Diag_OffCycleTask(void)', 1)[1].split('\nstatic ', 1)[0]
        self.assertIn('g_off_cycle.remaining_ms -= consumed;', task)
        self.assertIn('if (g_off_cycle.remaining_ms == 0U)', task)
        self.assertIn('MotorDriver_StartOffCyclePulseMs(id, positive, g_off_cycle.remaining_ms)', task)
        self.assertIn('MotorDriver_GetOffCycleRecoveryMs()', task)
        self.assertIn('cause=COMMAND_AGE,trigger_age_ms=', task)
        self.assertIn('record.off_cycle ? "#OFFCYCLE" : "#WEBPD"', diag)
        self.assertIn('#OFFCYCLE,config,version=2', diag)

    def test_small_angle_longer_pulse_revision_keeps_bounded_exposure(self):
        config = (ROOT / '2026_Capstone/Inc/app_config.h').read_text(encoding='utf-8')
        expected = {
            'BODY_WEB_START_DEG': 0.4, 'BODY_WEB_START_HOLD_MS': 250,
            'BODY_WEB_STOP_DEG': 0.15, 'BODY_WEB_TUNING_REVISION': 4,
            'BODY_WEB_START_RATE_DPS': 8.0, 'BODY_WEB_RATE_HOLD_MS': 50,
            'BODY_WEB_DEFAULT_KP': 3.0, 'BODY_WEB_DEFAULT_KD': 0.15,
            'BODY_WEB_PULSE_DUTY': 0.40, 'BODY_WEB_MAX_DUTY': 0.40,
            'BODY_WEB_MIN_PULSE_MS': 150, 'BODY_WEB_MAX_PULSE_MS': 180,
            'BODY_WEB_COAST_MS': 1500, 'BODY_WEB_BUDGET_WINDOW_MS': 10000,
            'BODY_WEB_MAX_STARTS_IN_WINDOW': 2, 'BODY_WEB_MAX_ON_IN_WINDOW_MS': 360,
            'BODY_WEB_DIRECTION_DEADBAND': 0.005,
            'BODY_WEB_ERROR_GROWTH_DEG': 0.5, 'BODY_WEB_ERROR_GROWTH_HOLD_MS': 250,
            'BODY_AUTO_START': 0, 'APP_IWDG_ENABLED': 1,
            'ACTIVE_COMMAND_TIMEOUT_MS': 500,
        }
        for name, value in expected.items():
            with self.subTest(setting=name):
                match = re.search(r'^#define\s+'+name+r'\s+([0-9.]+)[fU]?\s*$', config, re.M)
                self.assertIsNotNone(match)
                self.assertEqual(float(match[1]), value)
        model = (ROOT / '2026_Capstone/Src/body_pd.c').read_text(encoding='utf-8')
        self.assertIn('fabsf(rate_dps[axis]) >= BODY_WEB_START_RATE_DPS', model)
        self.assertIn('fabsf(decision->rate_dps[axis]) >= BODY_WEB_START_RATE_DPS', model)
        self.assertNotIn('Encoder_', model)  # No untrusted motor-angle feedback.
        diag = (ROOT / '2026_Capstone/Src/commissioning.c').read_text(encoding='utf-8')
        self.assertIn('#define APP_CONTROL_RELEASE', config)
        self.assertIn('"2026-10-02-final-pd-v8.4"', config)
        self.assertIn('"#DIAG,firmware=" APP_CONTROL_RELEASE', diag)
        self.assertIn('min_pulse_ms=%lu,max_pulse_ms=%lu,timeout_recovery=1', diag)

    def test_error_growth_is_angle_only_confirmed_with_output_off(self):
        diag = (ROOT / '2026_Capstone/Src/commissioning.c').read_text(encoding='utf-8')
        check = diag.split('if (web_feedback_pending &&', 1)[1].split('web_feedback_pending = false;', 1)[0]
        self.assertIn('angle_error > g_body_web.before_pulse_angle_deg + BODY_WEB_ERROR_GROWTH_DEG', check)
        self.assertIn('g_body_web.error_growth_elapsed_ms >= BODY_WEB_ERROR_GROWTH_HOLD_MS', check)
        self.assertIn('!MotorDriver_IsWebOutputActive()', check)
        self.assertIn('g_body_web.rest_ms == 0U', check)
        self.assertIn('return;', check)
        self.assertNotIn('MotorDriver_ApplyWebOutput', check)
        self.assertNotIn('metric >', check)
        stop = diag.split('static void Diag_WebResponseStop(', 1)[1].split('\nstatic ', 1)[0]
        self.assertLess(stop.index('Diag_WebStop(reason, FAULT_NONE);'), stop.index('DebugLog_Printf('))
        self.assertIn('#WEBPD,response_stop,run=%lu,', stop)
        self.assertIn('cause_not_identified=1', stop)

    def test_watchdog_only_petted_by_completed_foreground(self):
        main = (ROOT / '2026_Capstone/Src/main.c').read_text(encoding='utf-8')
        self.assertLess(main.index('App_Init();'), main.index('AppWatchdog_Start()'))
        self.assertLess(main.index('App_Task();'), main.index('AppWatchdog_Refresh();'))
        self.assertEqual(main.count('AppWatchdog_Refresh();'), 1)
        irq = (ROOT / '2026_Capstone/Src/stm32f4xx_it.c').read_text(encoding='utf-8')
        self.assertNotIn('AppWatchdog_Refresh', irq)
        self.assertNotIn('0xAAAA', irq)
        self.assertIn('Commissioning_SafetyTick(HAL_GetTick())', irq)

    def test_pulse_diagnostics_do_not_format_uart_in_driver_or_live_pulse(self):
        driver = (ROOT / '2026_Capstone/Src/motor.c').read_text(encoding='utf-8')
        diag = (ROOT / '2026_Capstone/Src/commissioning.c').read_text(encoding='utf-8')
        self.assertNotIn('DebugLog_', driver)
        self.assertIn('MOTOR_WEB_DIAGNOSTIC_QUEUE_SIZE 8U', driver)
        self.assertIn('__HAL_TIM_GET_COMPARE(hardware->rpwm_timer', driver)
        self.assertIn('timer->Instance->BDTR & TIM_BDTR_MOE', driver)
        self.assertIn('if (!MotorDriver_AreAllDisabled() || DebugLog_GetFreeByteCount() < 1200U', diag)
        self.assertIn('physical_pwm_verified=0', diag)
        self.assertIn('web_pulse_diag=1', diag)

    def test_reset_flags_captured_before_init_and_error_coasts(self):
        main = (ROOT / '2026_Capstone/Src/main.c').read_text(encoding='utf-8')
        self.assertLess(main.index('reset_status = RCC->CSR'), main.index('HAL_Init();'))
        self.assertIn('requires_OFF_then_ON=1', main)
        error = main[main.index('void Error_Handler(void)'):]
        self.assertLess(error.index('MotorDriver_DisableAll();'), error.index('__disable_irq();'))

    def test_command_timeout_recovery_is_selective_and_off_only(self):
        diag = (ROOT / '2026_Capstone/Src/commissioning.c').read_text(encoding='utf-8')
        recovery = diag.split('static bool Diag_WebAcceptOff(', 1)[1].split('\nstatic ', 1)[0]
        self.assertIn('command->valid && !command->active_enabled', recovery)
        self.assertIn('command->active_override_valid', recovery)
        self.assertIn('<= ACTIVE_COMMAND_TIMEOUT_MS', recovery)
        self.assertIn('MotorDriver_AreAllDisabled()', recovery)
        self.assertLess(recovery.index('__disable_irq();'), recovery.index('now = HAL_GetTick();'))
        self.assertLess(recovery.index('Fault_Clear(FAULT_COMMAND_TIMEOUT);'), recovery.index('__set_PRIMASK(irq_state);'))
        self.assertNotIn('Fault_ClearAll', recovery)
        self.assertNotIn('MotorDriver_Begin', recovery)
        self.assertNotIn('Calibration(', recovery)
        self.assertIn('requires_fresh_ON=1', recovery)
        timeout = diag.split('static void Diag_WebCommandTimeout(', 1)[1].split('\nstatic ', 1)[0]
        self.assertLess(timeout.index('Diag_WebStop(2U, FAULT_COMMAND_TIMEOUT);'), timeout.index('DebugLog_Printf('))
        self.assertIn('timeout_recovery=1', diag)

    def test_stop_button_does_not_send_commands_on_load(self):
        dashboard = (ROOT / 'web/frontend/src/components/DashboardApp.tsx').read_text(encoding='utf-8')
        stop = dashboard.split('const stopActive = async () => {', 1)[1].split('\n  };', 1)[0]
        self.assertIn('await setActive(false)', stop)
        self.assertNotIn('window.confirm', stop)
        self.assertNotIn('setActive(true)', stop)
        self.assertIn('onClick={stopActive}', dashboard)
        self.assertNotIn('useEffect', dashboard)


if __name__ == '__main__':
    unittest.main()
