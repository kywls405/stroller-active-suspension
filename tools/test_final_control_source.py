"""Final release selection and publication contract, no hardware/network."""
from pathlib import Path
import re
import unittest

ROOT = Path(__file__).resolve().parents[1]


class FinalControlSourceTest(unittest.TestCase):
    def test_final_defaults_choose_pd_and_off_never_selects_a_bench_owner(self):
        config = (ROOT / '2026_Capstone/Inc/app_config.h').read_text(encoding='utf-8')
        for name in ('MOTOR_STANDALONE_CYCLE_MODE', 'MOTOR_OFF_CYCLE_MODE', 'BODY_AUTO_START',
                     'MOTOR_RESPONSE_TEST_MODE', 'BODY_PD_TEST_MODE', 'RL_BENCH_TEST_MODE',
                     'MOTOR_SEQUENCE_TEST_MODE'):
            match = re.search(r'^#define\s+' + name + r'\s+(\d+)\s*$', config, re.M)
            self.assertIsNotNone(match, name)
            self.assertEqual(int(match[1]), 0, name)
        for name in ('COMMISSIONING_MODE', 'IMU_PD_SHADOW_MODE', 'BODY_WEB_PD_MODE'):
            self.assertRegex(config, r'#else\s+(?:/\*[^*]*\*/\s+)?#define\s+' + name + r'\s+1')
        self.assertIn('"2026-10-02-final-pd-v8.4"', config)

    def test_last_tuning_is_preserved_without_encoder_feedback(self):
        config = (ROOT / '2026_Capstone/Inc/app_config.h').read_text(encoding='utf-8')
        expected = {'BODY_WEB_DEFAULT_KP': 3.0, 'BODY_WEB_DEFAULT_KD': 0.15,
                    'BODY_WEB_START_DEG': 0.4, 'BODY_WEB_STOP_DEG': 0.15,
                    'BODY_WEB_START_HOLD_MS': 250, 'BODY_WEB_PULSE_DUTY': 0.4,
                    'BODY_WEB_MIN_PULSE_MS': 150, 'BODY_WEB_MAX_PULSE_MS': 180,
                    'BODY_WEB_COAST_MS': 1500, 'BODY_WEB_MAX_STARTS_IN_WINDOW': 2,
                    'BODY_WEB_MAX_ON_IN_WINDOW_MS': 360}
        for name, value in expected.items():
            match = re.search(r'^#define\s+' + name + r'\s+([\d.]+)[fU]?\s*$', config, re.M)
            self.assertIsNotNone(match, name)
            self.assertEqual(float(match[1]), value, name)
        pd = (ROOT / '2026_Capstone/Src/body_pd.c').read_text(encoding='utf-8')
        self.assertIn('-context->kp * control_error -', pd)
        self.assertIn('context->kd * decision->rate_dps[axis]', pd)
        self.assertNotIn('Encoder_', pd)

    def test_explicit_off_stops_before_new_on_and_keeps_reference(self):
        app = (ROOT / '2026_Capstone/Src/commissioning.c').read_text(encoding='utf-8')
        task = app.split('static void Diag_WebTask(void)', 1)[1].split('\n#if (MOTOR_OFF_CYCLE_MODE', 1)[0]
        self.assertIn('Diag_WebStop(1U, FAULT_NONE)', task)
        self.assertIn('web_allow_start || auto_requested', task)
        self.assertIn('command_fresh && explicit_override && command.active_enabled', task)
        self.assertIn('g_body_feedback.reference_deg[axis]', task)
        self.assertIn('web_OFF_stops=%u', app)
        self.assertIn('MOTOR_OFF_CYCLE_MODE == 0', app)

    def test_readme_and_release_guide_match_final_profile(self):
        readme = (ROOT / 'README.md').read_text(encoding='utf-8')
        guide = (ROOT / 'docs/STM32_FINAL_CONTROL.md').read_text(encoding='utf-8')
        for setting in ('MOTOR_STANDALONE_CYCLE_MODE=0', 'MOTOR_OFF_CYCLE_MODE=0', 'BODY_WEB_PD_MODE=1'):
            self.assertIn(setting, readme)
            self.assertIn(setting, guide)
        self.assertIn('Display_Video.mp4', readme)
        self.assertIn('최종 제출 보고서 PDF', readme)
        self.assertIn('150~180', guide)
        self.assertIn('승차 안전', guide)


if __name__ == '__main__':
    unittest.main()
