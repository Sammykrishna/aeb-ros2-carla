import numpy as np
import pytest

from aeb_bringup.regression_stats import (check_expectations, latency_rollup, latency_summary, markdown_report, summarize,
                                          wilson_interval)
from aeb_bringup.scenario_cfg import TARGET_MODELS, jitter_cfg

CCR = dict(type="stationary", ego_kmh=50, target_kmh=0, gap_m=80)


def run(scenario: str, result: str, **extra) -> dict:
    return dict(scenario=scenario, seed=0, result=result, min_gap_m=5.0, **extra)


def test_wilson_interval_all_passes_has_a_lower_bound_well_below_one():
    low, high = wilson_interval(10, 10)
    assert low == pytest.approx(0.722, abs=0.01) and high == pytest.approx(1.0)


def test_wilson_interval_shrinks_with_more_runs():
    assert wilson_interval(30, 30)[0] > wilson_interval(10, 10)[0]


def test_wilson_interval_handles_no_runs_and_no_passes():
    assert wilson_interval(0, 0) == (0.0, 1.0)
    assert wilson_interval(0, 10)[0] == 0.0


def test_summarize_counts_and_pass_rate():
    runs = [run("CCRs_50", "PASS")] * 8 + [run("CCRs_50", "COLLISION", impact_kmh=20.0)] * 2
    s = summarize(runs)["CCRs_50"]
    assert s["runs"] == 10 and s["passes"] == 8 and s["pass_rate"] == 0.8
    assert s["counts"] == {"COLLISION": 2, "PASS": 8} and s["impact_kmh"]["max"] == 20.0


def test_summarize_ignores_the_placeholder_gap_of_runs_without_a_target():
    runs = [dict(scenario="FP_none", seed=0, result="PASS", min_gap_m=999.0)]
    assert summarize(runs)["FP_none"]["min_gap_m"] is None


def test_pass_rate_expectation_is_checked():
    runs = [run("CCRs_50", "PASS")] * 8 + [run("CCRs_50", "COLLISION", impact_kmh=20.0)] * 2
    assert check_expectations(summarize(runs), {"CCRs_50": {"min_pass_rate": 0.9}}).keys() == {"CCRs_50"}
    assert not check_expectations(summarize(runs), {"CCRs_50": {"min_pass_rate": 0.8}})


def test_any_false_brake_fails_a_false_positive_scenario():
    runs = [run("FP_none", "PASS")] * 9 + [run("FP_none", "FALSE_BRAKE")]
    assert "FP_none" in check_expectations(summarize(runs), {"FP_none": {"min_pass_rate": 1.0}})


MITIGATE = {"CCRb_50_d6": {"expect": "mitigate", "max_median_impact_kmh": 32, "max_p95_impact_kmh": 40}}


def hits(*impacts_kmh: float) -> list[dict]:
    return [run("CCRb_50_d6", "COLLISION", impact_kmh=v) for v in impacts_kmh]


def test_mitigation_tolerates_a_single_tail_run():
    assert not check_expectations(summarize(hits(*[28.0] * 29, 45.0)), MITIGATE)


def test_mitigation_fails_when_the_typical_impact_is_too_high():
    found = check_expectations(summarize(hits(*[33.0] * 30)), MITIGATE)
    assert "median" in found["CCRb_50_d6"][0]


def test_mitigation_fails_when_the_tail_is_too_heavy():
    found = check_expectations(summarize(hits(*[28.0] * 27, *[45.0] * 3)), MITIGATE)
    assert "95th percentile" in found["CCRb_50_d6"][0]


def test_avoided_collisions_count_as_zero_impact():
    runs = [run("CCRb_50_d6", "PASS", impact_kmh=0.0)] * 3 + hits(30.0)
    assert summarize(runs)["CCRb_50_d6"]["impact_median_kmh"] == 0.0


def test_mitigation_rejects_results_other_than_pass_or_collision():
    runs = hits(25.0) + [run("CCRb_50_d6", "INVALID")]
    assert "unexpected" in check_expectations(summarize(runs), MITIGATE)["CCRb_50_d6"][0]


def moving(gap_m: float) -> dict:
    return run("CCRm_50_20", "PASS", first_brake_gap_m=gap_m, first_brake_kmh=50.0, target_kmh=20.0)


def test_first_brake_ttc_uses_the_speed_relative_to_the_target():
    assert summarize([moving(25.0)])["CCRm_50_20"]["first_brake_ttc_s"]["max"] == pytest.approx(3.0)


def test_one_early_brake_fails_a_run_that_still_stopped_clear():
    limit = {"CCRm_50_20": {"max_first_brake_ttc_s": 2.5}}
    assert not check_expectations(summarize([moving(15.0)] * 30), limit)
    found = check_expectations(summarize([moving(15.0)] * 29 + [moving(26.0)]), limit)
    assert "braked too early" in found["CCRm_50_20"][0]


def test_braking_leads_are_limited_by_distance_and_get_no_ttc():
    runs = [run("CCRb_50_d2", "PASS", first_brake_gap_m=36.0, first_brake_kmh=50.0, target_kmh=50.0, brake_after_s=1.0)]
    summary = summarize(runs)
    assert summary["CCRb_50_d2"]["first_brake_ttc_s"] is None
    assert "gap" in check_expectations(summary, {"CCRb_50_d2": {"max_first_brake_gap_m": 31}})["CCRb_50_d2"][0]


def test_markdown_report_lists_violations():
    runs = [run("CCRs_50", "COLLISION", impact_kmh=20.0)] * 3
    summary = summarize(runs)
    text = markdown_report(summary, check_expectations(summary, {}))
    assert "| CCRs_50 | 3 | 0 | 0% |" in text and "Expectations not met" in text


def test_jitter_is_reproducible_and_bounded():
    a, b = jitter_cfg(CCR, np.random.default_rng(3)), jitter_cfg(CCR, np.random.default_rng(3))
    assert a == b and a != jitter_cfg(CCR, np.random.default_rng(4))
    assert 49.0 <= a["ego_kmh"] <= 51.0 and 76.0 <= a["gap_m"] <= 84.0 and abs(a["lateral_offset_m"]) <= 0.2
    assert a["target_model"] in TARGET_MODELS


def test_jitter_keeps_a_stationary_target_stationary_and_a_missing_target_missing():
    assert jitter_cfg(CCR, np.random.default_rng(0))["target_kmh"] == 0
    out = jitter_cfg(dict(type="none", no_target=True, ego_kmh=50, gap_m=0), np.random.default_rng(0))
    assert "target_model" not in out and out["gap_m"] == 0


def test_jitter_moves_the_braking_onset_of_a_braking_lead():
    cfg = dict(type="braking", ego_kmh=50, target_kmh=50, gap_m=12, brake_after_s=1.0, target_decel_mps2=6.0)
    assert abs(jitter_cfg(cfg, np.random.default_rng(1))["brake_after_s"] - 1.0) <= 0.2


def test_summarize_skips_the_gap_of_false_positive_runs_that_drive_past_the_target():
    runs = [dict(scenario="FP_adjacent", seed=0, result="PASS", min_gap_m=-57.0, false_positive=True)]
    assert summarize(runs)["FP_adjacent"]["min_gap_m"] is None


def test_latency_summary_percentiles():
    out = latency_summary([10.0, 20.0, 30.0, 40.0, 100.0])
    assert out["objects_received"] == 5
    assert out["latency_p50_ms"] == 30.0
    assert out["latency_max_ms"] == 100.0


def test_latency_summary_without_objects():
    assert latency_summary([])["latency_p50_ms"] is None


def test_latency_rollup_delivered_fraction():
    runs = [dict(frames_sent=100, objects_received=90, latency_p50_ms=20.0, latency_p95_ms=40.0, latency_max_ms=60.0),
            dict(frames_sent=100, objects_received=100, latency_p50_ms=30.0, latency_p95_ms=50.0, latency_max_ms=90.0)]
    out = latency_rollup(runs)
    assert out["delivered"] == 0.95
    assert out["p50_ms"] == 25.0
    assert out["worst_ms"] == 90.0


def test_a_single_impact_above_the_limit_breaks_a_worst_impact_mark():
    runs = [run("PED", "PASS")] * 9 + [run("PED", "COLLISION", impact_kmh=26.0)]
    found = check_expectations(summarize(runs), {"PED": {"max_impact_kmh": 25}})
    assert "worst impact 26.0" in found["PED"][0]
    assert not check_expectations(summarize(runs), {"PED": {"max_impact_kmh": 26}})


def test_a_mark_of_zero_means_no_impact_at_all():
    runs = [run("PED", "PASS")] * 9 + [run("PED", "COLLISION", impact_kmh=3.0)]
    assert "PED" in check_expectations(summarize(runs), {"PED": {"max_impact_kmh": 0}})
    assert not check_expectations(summarize([run("PED", "PASS")] * 10), {"PED": {"max_impact_kmh": 0}})


def test_an_invalid_run_cannot_meet_a_worst_impact_mark():
    runs = [run("PED", "PASS")] * 9 + [run("PED", "INVALID")]
    assert "PED" in check_expectations(summarize(runs), {"PED": {"max_impact_kmh": 25}})
