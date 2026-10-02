from app.device_ingest import SequenceTracker


def test_sequence_gap_counts_loss() -> None:
    tracker = SequenceTracker()
    tracker.update(10, 10_000)
    result = tracker.update(14, 14_000)
    assert result["packet_event"] == "gap"
    assert result["packet_lost"] == 3


def test_sequence_wrap_is_not_reboot() -> None:
    tracker = SequenceTracker()
    tracker.update(0xFFFFFFFF, 0xFFFFFF00)
    result = tracker.update(0, 500)
    assert result["packet_event"] == "wrap"
    assert tracker.reboot_count == 0


def test_sequence_reboot_uses_clock_reset() -> None:
    tracker = SequenceTracker()
    tracker.update(5_000, 9_000_000)
    result = tracker.update(0, 1_000)
    assert result["packet_event"] == "reboot"

