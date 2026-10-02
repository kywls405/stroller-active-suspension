import unittest

from analyze_commissioning import analyze, elapsed_ms


def record(index=0, time=100, count=10, phase=2):
    return "\n".join((
        f"D,1,{index},{time},{phase},1,1,150,1,0,15,0,2000",
        f"E,1,{index},10,0,0,0,{count},0,0,0,2,0,0,0,150,0,0,0",
        f"C,1,{index},{time},0,0,-1000,0,0,0",
        f"S,1,{index},{index + 1},{time},0,0,1000,0,0,0",
    ))


def shadow(index=0, time=100, pd_time=100, mask=9, duties=(100, 0, 0, -100)):
    values = [1, index, time, 2, 47, 1, 10, 200, 0, 0, 0, pd_time,
              1000, -2000, 300, 200, -100, 400, mask, *duties]
    return "P," + ",".join(str(v) for v in values)


def response_record(index=0, time=100, phase=9, enabled=1,
                    duties=(150, 0, 0, 0), seat_seq=1, mask=1, requested=150):
    return "\n".join((
        f"D,1,{index},{time},{phase},1,{mask},{requested},{enabled},0,15,2048,2000",
        f"E,1,{index},10,0,0,0,100000,0,0,0,20000,0,0,0," + ",".join(str(d) for d in duties),
        f"C,1,{index},{time},0,0,-1000,0,0,0",
        f"S,1,{index},{seat_seq},100,0,0,1000,0,0,0",
    ))


def response(index=0, time=100, enabled=1, duties=(150, 0, 0, 0), seat_roll=1000):
    values = [1, index, time, 2, 1, 7, 0, 0, seat_roll, -2000,
              0, 300, 10, 200, 0, 0, bool(enabled), enabled, *duties]
    return "R," + ",".join(str(int(v)) for v in values)


def completed_pulse(run=1, mask=1, seat_delta=2000, output=True, signed_permille=400):
    duty = tuple(signed_permille if output and mask & (1 << i) else 0 for i in range(4))
    lines = [f"#DIAG,begin,run={run},label=response",
             f"#RESPONSE,run={run},mask={mask},requested_permille={signed_permille},pulse_ms=100"]
    for index, (time, phase, enabled, duties, seq, roll) in enumerate((
        (100, 8, 0, (0, 0, 0, 0), 1, 0),
        (350, 9, mask if output else 0, duty, 2, 0),
        (500, 10, 0, (0, 0, 0, 0), 3, seat_delta),
    )):
        raw = response_record(index, time, phase, enabled, duties, seq, mask, signed_permille)
        live = response(index, time, enabled, duties, roll)
        raw = "\n".join(line.replace(",1,", f",{run},", 1) for line in raw.splitlines())
        lines.extend((raw, live.replace(",1,", f",{run},", 1)))
    lines.append(f"#DIAG,response_complete,run={run}")
    return "\n".join(lines)


def feedback(index=0, time=100, enabled=6, duties=(0, 400, 400, 0),
             error=(-500, 0), pulses=1, on_ms=100, age=0):
    values = [1, index, time, 2, 1, *error, 0, 0, 2000, 0,
              6, 400, 100, 1, bool(enabled), pulses, on_ms, enabled, *duties, age]
    return 'B,' + ','.join(str(int(v)) for v in values)


def feedback_begin():
    return ('#DIAG,begin,run=1,label=body_feedback\n'
            '#FEEDBACK,begin,run=1,mode=2,run_ms=1000,kp_milli=4000,kd_milli=200,'
            'target_roll_mdeg=500,target_pitch_mdeg=0,cal_id=1')


def web_trace(index=0, time=100, enabled=6, duties=(0, 500, 500, 0),
              on_ms=100, body_age=0, command_age=0, error=(-500, 0)):
    return 'W,' + ','.join(str(v) for v in (
        1, index, time, 1, 0, 1, *error, 0, 0, 3000, 0, 6, 500,
        enabled, *duties, on_ms, command_age, body_age, 100))


def runtime_trace(index=0, time=100, enabled=6, duties=(0, 500, 500, 0),
                  updates=2000, body_age=0, command_age=0xFFFFFFFF, remote=0):
    return 'A,' + ','.join(str(v) for v in (
        1, index, time, 1, 0, 1, -500, 0, 0, 0, 2250, 0, 6, 500,
        enabled, *duties, updates, command_age, body_age, remote))


class AnalysisTest(unittest.TestCase):
    def test_live_and_dump_are_deduplicated(self):
        data = record() + "\n" + record()
        result = analyze(data)
        self.assertEqual(result["complete_records"], 1)
        self.assertEqual(result["conflicting_duplicate_rows"], [])

    def test_motor_columns_and_dt_are_correct(self):
        result = analyze(record() + "\n" + record(1, 110, 20))
        motor = result["runs"][0]["steps"][0]["motors"][0]
        self.assertEqual(motor["observed_count_change"], 10)
        self.assertEqual(motor["mean_cps_from_last_update"], 1000)
        self.assertEqual(motor["mean_applied_permille"], 150)
        self.assertFalse(result["runs"][0]["steps"][0]["motors"][1]["selected"])

    def test_partial_and_malformed_serial_rows(self):
        result = analyze(record() + "\nD,2,0,100\nD,2,1,100,0,1,0,0,0,0,15,0,2000")
        self.assertEqual(result["complete_records"], 1)
        self.assertEqual(result["incomplete_records"], 1)
        self.assertEqual(len(result["malformed_lines"]), 1)

    def test_reboot_does_not_merge_run_ids(self):
        data = "#DIAG,firmware=v1\n" + record() + "\n#DIAG,firmware=v1\n" + record()
        result = analyze(data)
        self.assertEqual(len(result["runs"]), 2)
        self.assertEqual(result["complete_records"], 2)

    def test_stale_data_is_not_used_as_stationary_bias(self):
        data = "#DIAG,begin,run=1,label=rest\n" + record(phase=4).replace(
            ",1,0,15,0,2000", ",1,0,3,0,2000")
        result = analyze(data)
        self.assertEqual(result["runs"][0]["chassis_quiet_mg_mdps"][0]["n"], 0)

    def test_tick_wrap(self):
        self.assertEqual(elapsed_ms(4, 0xFFFFFFFE), 6)

    def test_shadow_optional_and_live_dump_dedup(self):
        result = analyze(record() + "\n" + shadow() + "\n" + record())
        self.assertEqual(result["complete_records"], 1)
        self.assertEqual(result["format"], "commissioning-v2")
        model = result["shadow_runs"][0]
        self.assertEqual(model["prediction_errors"][0]["mean"], 1000)
        self.assertEqual(model["max_virtual_selected_motors"], 2)
        self.assertTrue(model["virtual_bounds_ok"])
        # Synthetic D/E fixture has a real output; do not conflate it with P.
        self.assertEqual(model["actual_output_nonzero_rows"], 1)

    def test_held_predictions_are_not_new_updates(self):
        result = analyze(shadow() + "\n" + shadow(1, 200, 100))
        model = result["shadow_runs"][0]
        self.assertEqual(model["trace_rows"], 2)
        self.assertEqual(model["observed_unique_predictions"], 1)
        self.assertEqual(model["flag_row_counts"]["seat_rate_low"], 2)
        self.assertEqual(result["incomplete_records"], 0)

    def test_shadow_bounds_and_malformed(self):
        result = analyze(shadow(mask=15, duties=(301, 100, 100, 100)) + "\nP,1,0")
        self.assertFalse(result["shadow_runs"][0]["virtual_bounds_ok"])
        self.assertEqual(result["malformed_lines"], [2])

    def test_shadow_reboots_and_calibration_events(self):
        data = "#DIAG,firmware=v2\n" + shadow() + "\n#IMUCAL,state=2,id=1\n"
        data += "#DIAG,firmware=v2\n" + shadow()
        result = analyze(data)
        self.assertEqual(len(result["shadow_runs"]), 2)
        self.assertEqual(sum(e["type"] == "#IMUCAL" for e in result["events"]), 1)

    def test_response_units_request_and_encoder_exception(self):
        data = "#DIAG,firmware=2026-10-01-v3\n#DIAG,begin,run=1,label=response\n"
        data += "#RESPONSE,run=1,mask=9,requested_permille=-400,pulse_ms=100\n"
        data += response_record(enabled=9, mask=9, requested=-400,
                                duties=(-400, 0, 0, -400)) + "\n"
        data += response(enabled=9, duties=(-400, 0, 0, -400))
        result = analyze(data)
        self.assertEqual(result["format"], "commissioning-v3")
        run = result["runs"][0]
        self.assertEqual(run["kind"], "bounded_motor_response")
        self.assertEqual(run["fault_codes"], [2048])
        self.assertIsNone(run["steps"][0]["motors"][0]["mean_cps_from_last_update"])
        r = result["response_runs"][0]
        self.assertTrue(r["request_bounds_ok"])
        self.assertTrue(r["observed_output_bounds_ok"])
        self.assertEqual(r["max_observed_enabled_motors"], 2)
        self.assertFalse(r["closed_loop_gain_tuning_ready"])
        self.assertEqual(r["pose_by_phase_unique_rx"]["drive"]["seat"][0]["mean"], 1000)

    def test_response_held_pose_dedup_and_change(self):
        data = []
        for index, (phase, seq, roll) in enumerate(((8, 1, 1000), (8, 1, 1000), (10, 2, 2500))):
            time = 100 + index * 50
            data.extend((response_record(index, time, phase, 0, (0, 0, 0, 0), seq),
                         response(index, time, 0, (0, 0, 0, 0), roll)))
        r = analyze("\n".join(data))["response_runs"][0]
        self.assertEqual(r["pose_by_phase_unique_rx"]["pre"]["seat"][0]["n"], 1)
        self.assertEqual(r["post_minus_pre_mean"]["seat"][0], 1500)

    def test_response_dump_does_not_require_live_R(self):
        result = analyze(response_record() + "\n" + response_record())
        self.assertEqual(result["complete_records"], 1)
        self.assertEqual(result["incomplete_records"], 0)
        r = result["response_runs"][0]
        self.assertEqual(r["trace_rows"], 0)
        self.assertTrue(r["observed_output_bounds_ok"])
        self.assertIsNone(r["request_bounds_ok"])

    def test_response_bad_requests_actual_bounds_and_malformed(self):
        data = "#RESPONSE,run=1,mask=9,requested_permille=401,pulse_ms=251\n"
        data += response(enabled=3, duties=(401, 100, 0, 0)) + "\nR,1,0"
        result = analyze(data)
        r = result["response_runs"][0]
        self.assertFalse(r["request_bounds_ok"])
        self.assertFalse(r["observed_output_bounds_ok"])
        self.assertEqual(r["max_observed_enabled_motors"], 2)
        self.assertEqual(result["malformed_lines"], [3])

    def test_response_reboot_and_duplicate_conflict(self):
        data = "#DIAG,firmware=2026-10-01-v3\n" + response() + "\n" + response()
        data += "\n" + response(seat_roll=2000)
        data += "\n#DIAG,firmware=2026-10-01-v3\n" + response()
        result = analyze(data)
        self.assertEqual(len(result["response_runs"]), 2)
        self.assertEqual(len(result["conflicting_duplicate_rows"]), 1)

    def test_passive_v3_boot_does_not_invent_motor_response(self):
        result = analyze("#DIAG,firmware=2026-10-01-v3\n" + shadow())
        self.assertEqual(result["format"], "commissioning-v3")
        self.assertEqual(result["response_runs"], [])

    def test_partial_response_request_event_does_not_crash(self):
        result = analyze("#RESPONSE,run=1,pulse_ms=50\n" + response())
        self.assertFalse(result["response_runs"][0]["request_bounds_ok"])

    def test_batch_coefficients_and_pair_comparison(self):
        data = "#DIAG,firmware=2026-10-01-v4\n" + "\n".join((
            completed_pulse(1, 1, 2000), completed_pulse(2, 1, 2000),
            completed_pulse(3, 8, 1000), completed_pulse(4, 9, 3200)))
        result = analyze(data)
        self.assertEqual(result["format"], "commissioning-v4")
        summary = result["response_coefficients"]
        fl = summary["groups"][0]
        self.assertEqual(fl["completed_trials"], 2)
        self.assertEqual(fl["sensors"]["seat"][0]["deg_per_signed_duty_second"]["mean"], 50)
        pair = summary["pair_vs_single_sum"][0]["sensors"]["seat"][0]
        self.assertEqual(pair["single_sum"], 75)
        self.assertEqual(pair["measured_pair"], 80)
        self.assertEqual(pair["pair_minus_single_sum"], 5)
        self.assertIsNone(summary["feedback_kp_kd"])

    def test_no_output_or_aborted_run_cannot_supply_coefficients(self):
        data = completed_pulse(output=False)
        result = analyze(data)
        self.assertFalse(result["response_runs"][0]["requested_output_seen"])
        self.assertEqual(result["response_coefficients"]["groups"], [])
        result = analyze(completed_pulse() + "\n#DIAG,aborted,run=1")
        self.assertEqual(result["response_coefficients"]["groups"], [])

    def test_dump_raw_imu_deduplicates_held_seat_packets(self):
        data = response_record() + "\n" + response_record(index=1, time=110)
        result = analyze(data)["response_runs"][0]
        raw = result["raw_imu_by_phase_unique_rx"]["drive"]
        self.assertEqual(raw["seat"][0]["n"], 1)
        self.assertEqual(raw["body"][0]["n"], 2)

    def test_bidirectional_opposite_deltas_and_asymmetry(self):
        data = "\n".join((completed_pulse(1, seat_delta=2000),
                          completed_pulse(2, seat_delta=-1000, signed_permille=-400)))
        summary = analyze(data)["response_coefficients"]
        check = summary["bidirectional_consistency"][0]["sensors"]["seat"][0]
        self.assertTrue(check["normalized_means_same_sign"])
        self.assertTrue(check["all_trials_agree_with_own_direction_mean"])
        self.assertEqual(check["minimum_trials"], 1)
        self.assertEqual(check["smaller_to_larger_normalized_magnitude_ratio"], 0.5)
        self.assertIsNone(summary["feedback_kp_kd"])

    def test_same_pose_direction_under_both_duty_signs_is_flagged(self):
        data = "\n".join((completed_pulse(1),
                          completed_pulse(2, signed_permille=-400)))
        check = analyze(data)["response_coefficients"]["bidirectional_consistency"][0]
        self.assertFalse(check["sensors"]["seat"][0]["normalized_means_same_sign"])

    def test_missing_direction_cannot_supply_bidirectional_check(self):
        summary = analyze(completed_pulse())["response_coefficients"]
        self.assertEqual(summary["bidirectional_consistency"], [])

    def test_feedback_is_not_open_loop_or_virtual_pd(self):
        raw = response_record(phase=12, enabled=6, duties=(0, 400, 400, 0), mask=6, requested=400)
        data = feedback_begin() + '\n' + raw + '\n' + feedback() + '\n' + feedback()
        data += '\n' + response(enabled=6, duties=(0, 400, 400, 0))
        data += ('\n#FEEDBACK,pulse,run=1,mask=6,requested_permille=400,pulse_ms=100,pulses=1,on_budget_ms=100'
                 '\n#FEEDBACK,complete,run=1,before_mdeg=500,after_mdeg=300,outputs_off=1')
        result = analyze(data)
        self.assertEqual(result['format'], 'commissioning-v5')
        self.assertEqual(result['response_runs'], [])
        self.assertEqual(result['response_coefficients']['groups'], [])
        self.assertEqual(result['runs'][0]['kind'], 'bounded_body_feedback')
        self.assertIsNone(result['runs'][0]['steps'][0]['motors'][1]['mean_cps_from_last_update'])
        f = result['body_feedback_runs'][0]
        self.assertEqual(f['trace_rows'], 1)
        self.assertEqual(f['unique_fresh_body_samples'], 1)
        self.assertTrue(f['completed'] and f['request_bounds_ok'] and f['observed_output_bounds_ok'])
        self.assertTrue(f['pulse_event_bounds_ok'] and f['any_actual_pwm_seen'])
        self.assertEqual(f['reported_error_norm_reduction_mdeg'], 200)
        self.assertIsNone(f['final_pd_gains'])
        self.assertFalse(f['stability_validated'])

    def test_feedback_demand_does_not_prove_output(self):
        data = feedback_begin() + '\n' + feedback(enabled=0, duties=(0, 0, 0, 0))
        f = analyze(data)['body_feedback_runs'][0]
        self.assertFalse(f['any_actual_pwm_seen'])
        self.assertFalse(f['completed'])
        self.assertTrue(f['observed_output_bounds_ok'])

    def test_feedback_malformed_reboot_and_conflict(self):
        data = '#DIAG,firmware=2026-10-01-v5\n' + feedback()
        data += '\n' + feedback(error=(-1000, 0)) + '\nB,1,0'
        data += '\n#DIAG,firmware=2026-10-01-v5\n' + feedback()
        result = analyze(data)
        self.assertEqual(len(result['body_feedback_runs']), 2)
        self.assertEqual(len(result['conflicting_duplicate_rows']), 1)
        self.assertEqual(len(result['malformed_lines']), 1)

    def test_feedback_bounds_and_bad_events(self):
        data = feedback_begin() + '\n' + feedback(enabled=15, duties=(500, 400, 400, 400), pulses=3, on_ms=300)
        data += '\n#FEEDBACK,pulse,run=1,mask=6'
        f = analyze(data)['body_feedback_runs'][0]
        self.assertFalse(f['observed_output_bounds_ok'])
        self.assertFalse(f['trace_budget_bounds_ok'])
        self.assertFalse(f['pulse_event_bounds_ok'])
        f = analyze('#FEEDBACK,begin,run=1,run_ms=1000')['body_feedback_runs'][0]
        self.assertFalse(f['request_bounds_ok'])

    def test_feedback_raw_only_held_body_and_stale(self):
        raw = response_record(phase=12, enabled=0, duties=(0, 0, 0, 0), mask=6, requested=400)
        f = analyze(raw)['body_feedback_runs'][0]
        self.assertEqual(f['trace_rows'], 0)
        self.assertEqual(f['encoder_trust'], 'untrusted_report_only')
        data = feedback_begin() + '\n' + raw + '\n' + feedback(enabled=0, duties=(0, 0, 0, 0))
        raw2 = response_record(index=1, time=110, phase=12, enabled=0, duties=(0, 0, 0, 0), mask=6)
        data += '\n' + raw2.replace('C,1,1,110,', 'C,1,1,100,') + '\n' + feedback(1, 110, 0, (0, 0, 0, 0))
        data += '\n' + response_record(index=2, time=120, phase=12) + '\n' + feedback(2, 120, age=31)
        self.assertEqual(analyze(data)['body_feedback_runs'][0]['unique_fresh_body_samples'], 1)

    def test_web_is_separate_from_response_and_encoder_speed(self):
        raw = response_record(phase=14, enabled=6, duties=(0, 500, 500, 0), mask=6, requested=500)
        data = '#DIAG,firmware=2026-10-01-v6\n#DIAG,begin,run=1,label=web_body_pd\n'
        data += raw + '\n' + web_trace() + '\n' + response(enabled=6, duties=(0, 500, 500, 0))
        data += '\n#WEBPD,pulse,run=1,mask=6,requested_permille=500,pulse_ms=100,on_budget_ms=100'
        result = analyze(data)
        self.assertEqual(result['format'], 'commissioning-v6')
        self.assertEqual(result['response_runs'], [])
        self.assertEqual(result['response_coefficients']['groups'], [])
        self.assertEqual(result['body_feedback_runs'], [])
        self.assertEqual(result['runs'][0]['kind'], 'bounded_web_body_pd')
        self.assertIsNone(result['runs'][0]['steps'][0]['motors'][1]['mean_cps_from_last_update'])
        w = result['web_body_pd_runs'][0]
        self.assertTrue(w['any_actual_pwm_seen'] and w['observed_output_bounds_ok'])
        self.assertTrue(w['pulse_event_bounds_ok'])
        self.assertEqual(w['unique_fresh_body_samples'], 1)
        self.assertEqual(w['max_observed_abs_permille'], 500)
        self.assertFalse(w['stability_validated'])

    def test_web_projection_is_not_output_and_stale_not_a_new_decision(self):
        data = web_trace(enabled=0, duties=(0, 0, 0, 0))
        w = analyze(data)['web_body_pd_runs'][0]
        self.assertFalse(w['any_actual_pwm_seen'])
        raw = response_record(phase=14, enabled=0, duties=(0, 0, 0, 0))
        self.assertEqual(analyze(raw + '\n' + web_trace(body_age=31))['web_body_pd_runs'][0]['unique_fresh_body_samples'], 0)
        self.assertEqual(analyze(raw + '\n' + web_trace(command_age=501))['web_body_pd_runs'][0]['unique_fresh_body_samples'], 0)
        self.assertEqual(analyze(raw.replace(',100,14,', ',100,7,') + '\n' + web_trace())['web_body_pd_runs'][0]['unique_fresh_body_samples'], 0)

    def test_web_malformed_bounds_reboot_and_conflict(self):
        data = '#DIAG,firmware=2026-10-01-v6\n' + web_trace(on_ms=601, duties=(0, 501, 501, 0))
        data += '\n' + web_trace() + '\nW,1,0\n#WEBPD,pulse,run=1,mask=6'
        data += '\n#DIAG,firmware=2026-10-01-v6\n' + web_trace()
        result = analyze(data)
        self.assertEqual(len(result['web_body_pd_runs']), 2)
        self.assertEqual(len(result['conflicting_duplicate_rows']), 1)
        self.assertEqual(len(result['malformed_lines']), 1)
        self.assertFalse(result['web_body_pd_runs'][0]['pulse_event_bounds_ok'])
        w = analyze(web_trace(on_ms=601, duties=(0, 501, 501, 0)))['web_body_pd_runs'][0]
        self.assertFalse(w['observed_output_bounds_ok'] or w['trace_budget_bounds_ok'])

    def test_web_raw_only_and_budget_events(self):
        w = analyze(response_record(phase=14))['web_body_pd_runs'][0]
        self.assertEqual(w['trace_rows'], 0)
        data = '#WEBPD,on,run=1\n#WEBPD,pulse,run=1,mask=6,requested_permille=500,pulse_ms=100,on_budget_ms=200'
        self.assertFalse(analyze(data)['web_body_pd_runs'][0]['pulse_event_bounds_ok'])
        data += '\n#WEBPD,off,run=1,reason=6,outputs_off=1'
        self.assertTrue(analyze(data)['web_body_pd_runs'][0]['outputs_off_reported'])

    def test_runtime_long_auto_is_not_fixed_response_or_budget(self):
        raw = response_record(phase=14, enabled=6, duties=(0, 500, 500, 0), mask=6, requested=500)
        data = '#DIAG,firmware=2026-10-01-v7\n#DIAG,begin,run=1,label=body_runtime\n'
        data += raw + '\n' + runtime_trace() + '\n' + response(enabled=6, duties=(0, 500, 500, 0))
        result = analyze(data)
        self.assertEqual(result['format'], 'commissioning-v7')
        self.assertEqual(result['response_runs'], [])
        self.assertEqual(result['web_body_pd_runs'], [])
        self.assertEqual(result['response_coefficients']['groups'], [])
        self.assertEqual(result['runs'][0]['kind'], 'continuous_body_pd')
        self.assertIsNone(result['runs'][0]['steps'][0]['motors'][1]['mean_cps_from_last_update'])
        a = result['continuous_body_pd_runs'][0]
        self.assertTrue(a['any_actual_pwm_seen'] and a['observed_output_bounds_ok'])
        self.assertEqual(a['unique_fresh_body_samples'], 1) # AUTO ignores missing network age.
        self.assertEqual(a['max_control_updates'], 2000)
        self.assertEqual(a['sources'], ['AUTO'])
        self.assertFalse(a['stability_validated'])

    def test_runtime_stale_remote_and_projection_not_output(self):
        raw = response_record(phase=14, enabled=0, duties=(0, 0, 0, 0))
        a = analyze(raw+'\n'+runtime_trace(enabled=0, duties=(0, 0, 0, 0)))['continuous_body_pd_runs'][0]
        self.assertFalse(a['any_actual_pwm_seen'])
        for trace in (runtime_trace(body_age=31), runtime_trace(remote=1, command_age=501)):
            self.assertEqual(analyze(raw+'\n'+trace)['continuous_body_pd_runs'][0]['unique_fresh_body_samples'], 0)
        a = analyze(raw+'\n'+runtime_trace(remote=1, command_age=0))['continuous_body_pd_runs'][0]
        self.assertEqual(a['sources'], ['WEB'])
        self.assertEqual(a['unique_fresh_body_samples'], 1)

    def test_runtime_raw_only_reboot_malformed_and_conflict(self):
        boot = '#DIAG,firmware=2026-10-01-v7\n'
        self.assertEqual(len(analyze(boot+response_record(phase=14))['continuous_body_pd_runs']), 1)
        data = boot+runtime_trace()+ '\n'+runtime_trace(updates=2001)+'\nA,1,0\n'
        data += boot+runtime_trace(duties=(0, 501, 501, 0))
        result = analyze(data)
        self.assertEqual(len(result['continuous_body_pd_runs']), 2)
        self.assertEqual(len(result['malformed_lines']), 1)
        self.assertEqual(len(result['conflicting_duplicate_rows']), 1)
        self.assertFalse(result['continuous_body_pd_runs'][1]['observed_output_bounds_ok'])

    def test_guarded_v8_policy_is_not_v7_continuous_or_response(self):
        data = '#DIAG,firmware=2026-10-01-v8\n#RESET,csr=0x20000000,boot_outputs=OFF\n'
        data += '#WEBPD,on,run=1,control=PULSE_GUARDED\n'
        data += response_record(phase=14, enabled=6, duties=(0, 400, 400, 0))+'\n'
        data += runtime_trace(remote=1, command_age=0, duties=(0, 400, 400, 0))+'\n'
        data += '#WEBPD,pulse,run=1,t_ms=100,mask=6,requested_permille=400,pulse_ms=80,window_starts=1,on_budget_ms=80\n'
        data += '#WEBPD,off,run=1,reason=10,reason_name=BODY_ERROR_NOT_REDUCING,outputs_off=1'
        result = analyze(data)
        self.assertEqual(result['format'], 'commissioning-v8')
        self.assertEqual(result['runs'][0]['kind'], 'guarded_body_pd')
        self.assertEqual(result['continuous_body_pd_runs'], [])
        self.assertEqual(result['response_runs'], [])
        self.assertEqual(result['web_body_pd_runs'], [])
        run = result['guarded_body_pd_runs'][0]
        self.assertTrue(run['observed_output_bounds_ok'] and run['requested_pulse_bounds_ok'])
        self.assertFalse(run['stability_validated'] or run['exact_drive_time_verified'])
        self.assertEqual(run['stop_reason_names'], ['BODY_ERROR_NOT_REDUCING'])
        self.assertEqual(run['pulse_requests'][0]['time_ms'], 100)

    def test_v81_raw_only_keeps_guarded_family_without_status_or_on_event(self):
        data = '#DIAG,firmware=2026-10-01-v8.1\n'
        data += response_record(phase=14, enabled=6, duties=(0, 400, 400, 0))
        result = analyze(data)
        self.assertEqual(result['format'], 'commissioning-v8')
        self.assertEqual(result['runs'][0]['kind'], 'guarded_body_pd')
        self.assertEqual(len(result['guarded_body_pd_runs']), 1)
        self.assertEqual(result['continuous_body_pd_runs'], [])
        self.assertTrue(result['guarded_body_pd_runs'][0]['observed_output_bounds_ok'])
        self.assertFalse(result['guarded_body_pd_runs'][0]['stability_validated'])
        bad = data.replace('-v8.1', '-v8.1-invalid')
        self.assertEqual(analyze(bad)['guarded_body_pd_runs'], [])
        revised = analyze(data.replace('-v8.1', '-v8.2'))
        self.assertEqual(revised['format'], 'commissioning-v8')
        self.assertEqual(revised['runs'][0]['kind'], 'guarded_body_pd')
        self.assertFalse(revised['guarded_body_pd_runs'][0]['stability_validated'])

    def test_guarded_invalid_output_dose_and_missing_actual_are_distinct(self):
        prefix = '#DIAG,firmware=2026-10-01-v8\n#WEBPD,on,run=1,control=PULSE_GUARDED\n'
        bad_pwm = analyze(prefix+runtime_trace(duties=(0, 500, 500, 0)))['guarded_body_pd_runs'][0]
        self.assertFalse(bad_pwm['observed_output_bounds_ok'])
        for fields in ('pulse_ms=81,window_starts=1,on_budget_ms=81',
                       'pulse_ms=80,window_starts=4,on_budget_ms=240',
                       'pulse_ms=80,window_starts=3,on_budget_ms=241', 'pulse_ms=oops'):
            run = analyze(prefix+'#WEBPD,pulse,run=1,mask=6,requested_permille=400,'+fields)['guarded_body_pd_runs'][0]
            self.assertFalse(run['requested_pulse_bounds_ok'])
            self.assertIsNone(run['observed_output_bounds_ok'])
            self.assertFalse(run['any_actual_pwm_seen'])

    def test_guarded_v83_accepts_two_longer_doses_without_claiming_motion(self):
        data = '#DIAG,firmware=2026-10-01-v8.3\n#WEBPD,on,run=1,control=PULSE_GUARDED\n'
        data += '#WEBPD,pulse,run=1,mask=6,requested_permille=400,pulse_ms=100,window_starts=1,on_budget_ms=100\n'
        data += '#WEBPD,pulse,run=1,mask=9,requested_permille=-400,pulse_ms=120,window_starts=2,on_budget_ms=220\n'
        data += '#WEBPD,response_stop,run=1,reason_name=BODY_ERROR_GROWING,basis=ANGLE_ONLY_PERSISTENT,observed_hold_ms=250\n'
        run = analyze(data)['guarded_body_pd_runs'][0]
        self.assertTrue(run['requested_pulse_bounds_ok'])
        self.assertEqual(run['pulse_policy']['revision'], 3)
        self.assertEqual(run['pulse_policy']['max_starts'], 2)
        self.assertIsNone(run['observed_output_bounds_ok'])
        self.assertFalse(run['exact_drive_time_verified'] or run['stability_validated'])

    def test_guarded_v83_rejects_short_long_third_and_excess_dose(self):
        prefix = '#DIAG,firmware=2026-10-01-v8.3\n#WEBPD,on,run=1,control=PULSE_GUARDED\n'
        for fields in ('pulse_ms=99,window_starts=1,on_budget_ms=100',
                       'pulse_ms=121,window_starts=1,on_budget_ms=121',
                       'pulse_ms=100,window_starts=3,on_budget_ms=240',
                       'pulse_ms=120,window_starts=2,on_budget_ms=241'):
            with self.subTest(fields=fields):
                event = '#WEBPD,pulse,run=1,mask=6,requested_permille=400,'+fields
                self.assertFalse(analyze(prefix+event)['guarded_body_pd_runs'][0]['requested_pulse_bounds_ok'])

    def test_guarded_v83_status_or_whitelisted_on_identifies_missing_boot(self):
        pulse = '#WEBPD,pulse,run=1,mask=6,requested_permille=400,pulse_ms=100,window_starts=1,on_budget_ms=100'
        for prefix in ('#WEBPD,status,version=8,revision=3\n#WEBPD,on,run=1,control=PULSE_GUARDED\n',
                       '#WEBPD,on,run=1,control=PULSE_GUARDED,min_pulse_ms=100,max_pulse_ms=120,max_starts=2,max_on_ms=240\n'):
            run = analyze(prefix+pulse)['guarded_body_pd_runs'][0]
            self.assertTrue(run['requested_pulse_bounds_ok'])
            self.assertEqual(run['pulse_policy']['revision'], 3)

    def test_guarded_v84_accepts_two_isolated_longer_doses(self):
        data = '#DIAG,firmware=2026-10-01-v8.4\n#WEBPD,on,run=1,control=PULSE_GUARDED\n'
        data += '#WEBPD,pulse,run=1,mask=6,requested_permille=400,pulse_ms=150,window_starts=1,on_budget_ms=150\n'
        data += '#WEBPD,pulse,run=1,mask=9,requested_permille=-400,pulse_ms=180,window_starts=2,on_budget_ms=330\n'
        run = analyze(data)['guarded_body_pd_runs'][0]
        self.assertTrue(run['requested_pulse_bounds_ok'])
        self.assertEqual(run['pulse_policy']['revision'], 4)
        self.assertEqual(run['pulse_policy']['max_on_ms'], 360)
        self.assertIsNone(run['observed_output_bounds_ok'])
        self.assertFalse(run['exact_drive_time_verified'] or run['stability_validated'])

    def test_guarded_v84_rejects_short_long_third_and_excess_dose(self):
        prefix = '#DIAG,firmware=2026-10-01-v8.4\n#WEBPD,on,run=1,control=PULSE_GUARDED\n'
        for fields in ('pulse_ms=149,window_starts=1,on_budget_ms=150',
                       'pulse_ms=181,window_starts=1,on_budget_ms=181',
                       'pulse_ms=150,window_starts=3,on_budget_ms=360',
                       'pulse_ms=180,window_starts=2,on_budget_ms=361'):
            with self.subTest(fields=fields):
                event = '#WEBPD,pulse,run=1,mask=6,requested_permille=400,'+fields
                self.assertFalse(analyze(prefix+event)['guarded_body_pd_runs'][0]['requested_pulse_bounds_ok'])

    def test_guarded_v84_status_or_whitelisted_on_identifies_missing_boot(self):
        pulse = '#WEBPD,pulse,run=1,mask=6,requested_permille=400,pulse_ms=150,window_starts=1,on_budget_ms=150'
        for prefix in ('#WEBPD,status,version=8,revision=4\n#WEBPD,on,run=1,control=PULSE_GUARDED\n',
                       '#WEBPD,on,run=1,control=PULSE_GUARDED,min_pulse_ms=150,max_pulse_ms=180,max_starts=2,max_on_ms=360\n'):
            run = analyze(prefix+pulse)['guarded_body_pd_runs'][0]
            self.assertTrue(run['requested_pulse_bounds_ok'])
            self.assertEqual(run['pulse_policy']['revision'], 4)

    def test_guarded_v84_rejects_old_or_untrusted_budget_metadata(self):
        prefix = '#DIAG,firmware=2026-10-01-v8.4\n#WEBPD,on,run=1,control=PULSE_GUARDED\n'
        pulse = '#WEBPD,pulse,run=1,mask=6,requested_permille=400,pulse_ms=150,window_starts=1,on_budget_ms=150'
        for bad in ('#WEBPD,status,version=8,revision=3\n',
                    '#WEBPD,status,version=8,revision=999\n',
                    '#WEBPD,on,run=1,control=PULSE_GUARDED,min_pulse_ms=150,max_pulse_ms=180,max_starts=2,max_on_ms=240\n',
                    '#WEBPD,on,run=1,control=PULSE_GUARDED,min_pulse_ms=150,max_pulse_ms=180,max_starts=2,max_on_ms=999\n'):
            with self.subTest(metadata=bad):
                run = analyze(prefix+bad+pulse)['guarded_body_pd_runs'][0]
                self.assertFalse(run['pulse_policy']['known_consistent'] or run['requested_pulse_bounds_ok'])

    def test_guarded_policy_conflicts_and_historical_limits_stay_distinct(self):
        pulse = '#WEBPD,pulse,run=1,mask=6,requested_permille=400,pulse_ms=100,window_starts=1,on_budget_ms=100'
        for bad in ('#WEBPD,status,version=8,revision=2\n',
                    '#WEBPD,status,version=8,revision=oops\n',
                    '#WEBPD,on,run=1,control=PULSE_GUARDED,min_pulse_ms=100,max_pulse_ms=1000,max_starts=2\n',
                    '#WEBPD,on,run=1,control=PULSE_GUARDED,min_pulse_ms=100,max_pulse_ms=120,max_starts=2,max_on_ms=999\n'):
            prefix = '#DIAG,firmware=2026-10-01-v8.3\n#WEBPD,on,run=1,control=PULSE_GUARDED\n'
            run = analyze(prefix+bad+pulse)['guarded_body_pd_runs'][0]
            self.assertFalse(run['pulse_policy']['known_consistent'] or run['requested_pulse_bounds_ok'])
        for revision, duration, valid in ((1, 20, True), (2, 60, True), (2, 20, False), (1, 120, False)):
            prefix = f'#DIAG,firmware=2026-10-01-v8.{revision}\n#WEBPD,on,run=1,control=PULSE_GUARDED\n'
            event = f'#WEBPD,pulse,run=1,mask=6,requested_permille=400,pulse_ms={duration},window_starts=1,on_budget_ms={duration}'
            self.assertEqual(analyze(prefix+event)['guarded_body_pd_runs'][0]['requested_pulse_bounds_ok'], valid)

    def test_feedback_held_complete_and_previous_pre_budget_excluded(self):
        data = feedback_begin() + '\n' + response_record(phase=11, enabled=0, duties=(0, 0, 0, 0))
        data += '\n' + feedback(on_ms=122, enabled=0, duties=(0, 0, 0, 0))
        data += '\n' + response_record(1, 110, phase=12) + '\n' + feedback(1, 110, on_ms=100)
        data += '\n' + response_record(2, 120, phase=7) + '\n' + feedback(2, 120, on_ms=100, error=(9999, 9999))
        f = analyze(data)['body_feedback_runs'][0]
        self.assertEqual(f['unique_fresh_body_samples'], 1)
        self.assertEqual(f['max_reported_reserved_on_ms'], 100)
        self.assertEqual(f['body_error_mdeg'][0]['max'], -500)

    def test_feedback_reported_completion_with_abort_not_completed(self):
        data = feedback_begin() + '\n#FEEDBACK,complete,run=1,outputs_off=1\n#DIAG,aborted,run=1'
        self.assertFalse(analyze(data)['body_feedback_runs'][0]['completed'])


if __name__ == "__main__":
    unittest.main()
