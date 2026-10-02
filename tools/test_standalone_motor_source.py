"""Opt-in motor-only profile and preserved control snapshot, no hardware access."""
from pathlib import Path
import hashlib
import json
import re
import unittest

ROOT = Path(__file__).resolve().parents[1]


class StandaloneSourceTest(unittest.TestCase):
    def test_opt_in_profile_and_timed_single_motor_limits(self):
        config = (ROOT / '2026_Capstone/Inc/app_config.h').read_text(encoding='utf-8')
        for name, value in {
            'MOTOR_STANDALONE_CYCLE_MODE': 0, 'MOTOR_STANDALONE_DUTY': 0.40,
            'MOTOR_STANDALONE_PULSE_MS': 200, 'MOTOR_STANDALONE_BOOT_DELAY_MS': 5000,
            'MOTOR_STANDALONE_GAP_MS': 5000, 'MOTOR_STANDALONE_HEARTBEAT_MS': 30,
        }.items():
            with self.subTest(setting=name):
                match = re.search(r'^#define\s+'+name+r'\s+([0-9.]+)[fU]?\s*$', config, re.M)
                self.assertIsNotNone(match)
                self.assertEqual(float(match[1]), value)
        for name in ('COMMISSIONING_MODE', 'IMU_PD_SHADOW_MODE', 'BODY_WEB_PD_MODE'):
            self.assertRegex(config, r'#if MOTOR_STANDALONE_CYCLE_MODE != 0\s+#define\s+'+name+r'\s+0')
        self.assertRegex(config, r'#if MOTOR_STANDALONE_CYCLE_MODE != 0\s+#define\s+MOTOR_MAX_SIMULTANEOUS_DRIVE\s+1U')
        self.assertRegex(config, r'#ifndef MOTOR_OFF_CYCLE_MODE\s+#define\s+MOTOR_OFF_CYCLE_MODE\s+0')

    def test_application_never_initializes_sensors_or_waits_for_commands(self):
        app = (ROOT / '2026_Capstone/Src/app_main.c').read_text(encoding='utf-8')
        active = app.split('#if MOTOR_STANDALONE_CYCLE_MODE != 0', 1)[1].split('#else /* Archived control profile', 1)[0]
        for forbidden in ('MPU6050_Init(', 'MPU6050_ReadSample(', 'ImuShadow_', 'Commissioning_',
                          'BodyPd_', 'Control_Update(', 'UNO_UART_GetControlCommand(', 'Encoder_StartAll(', 'Encoder_UpdateAll('):
            with self.subTest(forbidden=forbidden):
                self.assertNotIn(forbidden, active)
        self.assertEqual(active.count('MotorDriver_BeginStandaloneCycle()'), 1)  # Boot only, never in Task/recovery.
        self.assertIn('RCC_CSR_IWDGRSTF | RCC_CSR_WWDGRSTF', active)
        self.assertIn('bool App_ClearFault(void) { return false; }', active)
        self.assertIn('MotorId id = (MotorId)(g_motor_cycle.step/2U);', active)
        self.assertIn('(g_motor_cycle.step+1U) % (2U*MOTOR_COUNT)', active)

    def test_irq_deadline_and_actual_off_gap_survive_foreground_delay(self):
        driver = (ROOT / '2026_Capstone/Src/motor.c').read_text(encoding='utf-8')
        pulse = driver.split('bool MotorDriver_StartStandalonePulse(', 1)[1].split('\nbool ', 1)[0]
        self.assertNotIn('for (', pulse)
        self.assertLess(pulse.index('standalone_start_ms = now;'), pulse.index('GPIO_PIN_SET'))
        heartbeat = driver.split('bool MotorDriver_StandaloneHeartbeat(', 1)[1].split('\nuint32_t ', 1)[0]
        self.assertNotIn('standalone_start_ms =', heartbeat)
        self.assertIn('(uint32_t)(now_ms-standalone_start_ms) >= MOTOR_STANDALONE_PULSE_MS', driver)
        coast = driver.split('static void MotorDriver_CoastOutputs(', 1)[1].split('\nvoid ', 1)[0]
        self.assertLess(coast.index('MotorDriver_WriteCompare((MotorId)index, 0U, 0U)'), coast.index('standalone_coast_ms = HAL_GetTick()'))
        irq = (ROOT / '2026_Capstone/Src/stm32f4xx_it.c').read_text(encoding='utf-8')
        self.assertIn('if (MOTOR_STANDALONE_CYCLE_MODE != 0) { MotorDriver_ResponseSafetyTick(HAL_GetTick()); }', irq)

    def test_cli_cannot_switch_to_pd_or_rearm_after_stop(self):
        cli = (ROOT / '2026_Capstone/Src/debug_cli.c').read_text(encoding='utf-8')
        process = cli.split('static void DebugCLI_ProcessLine(', 1)[1]
        active = process.split('#if MOTOR_STANDALONE_CYCLE_MODE != 0', 1)[1].split('#else', 1)[0]
        self.assertIn('App_Disarm();', active)
        self.assertIn('App_EmergencyStop();', active)
        self.assertNotIn('Control_Set', active)
        self.assertNotIn('App_Arm()', active)
        self.assertNotIn('App_ClearFault()', active)
        self.assertNotIn('Commissioning_HandleCommand', active)

    def test_control_snapshot_hashes_are_intact(self):
        snapshot = ROOT / 'backups/stm32-control-v8.4-offcycle-v2-20261001-161140'
        manifest = json.loads((snapshot / 'SNAPSHOT_SHA256.json').read_text(encoding='utf-8'))
        self.assertGreaterEqual(len(manifest['files']), 80)
        for entry in manifest['files']:
            with self.subTest(file=entry['path']):
                path = (snapshot / entry['path']).resolve()
                self.assertTrue(path.is_relative_to(snapshot.resolve()))
                self.assertEqual(hashlib.sha256(path.read_bytes()).hexdigest().upper(), entry['sha256'])
        self.assertIn('BODY_WEB_DEFAULT_KP', (snapshot / '2026_Capstone/Inc/app_config.h').read_text(encoding='utf-8'))


if __name__ == '__main__':
    unittest.main()
