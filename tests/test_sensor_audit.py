import pytest

from tools.sensor_audit import NS, TopicAudit, build_report, new_audits


def test_rates_and_worst_gaps_from_synthetic_timestamps():
    audit = TopicAudit("sensor_msgs/msg/Image", "front_cam")
    for header_s, receive_s in ((1.0, 10.0), (1.1, 10.1), (1.3, 10.25)):
        audit.add(
            type_ok=True,
            frame_id="front_cam",
            header_ns=round(header_s * NS),
            receive_ns=round(receive_s * NS),
        )

    topic = build_report({"/camera/cam1/image_raw": audit})["topics"]["/camera/cam1/image_raw"]

    assert topic["count"] == 3
    assert topic["header_rate_hz"] == pytest.approx(2 / 0.3)
    assert topic["receive_rate_hz"] == pytest.approx(2 / 0.25)
    assert topic["worst_header_gap_s"] == pytest.approx(0.2)
    assert topic["worst_receive_gap_s"] == pytest.approx(0.15)
    assert topic["worst_gap_s"] == pytest.approx(0.2)
    assert topic["header_regressions"] == 0
    assert topic["frame_ids"] == {"front_cam": 3}


def test_header_regression_and_wrong_frame_are_failures():
    audit = TopicAudit("sensor_msgs/msg/Image", "front_cam")
    audit.add(type_ok=True, frame_id="front_cam", header_ns=2 * NS, receive_ns=5 * NS)
    audit.add(type_ok=True, frame_id="rear_cam", header_ns=1 * NS, receive_ns=5 * NS + 100_000_000)

    report = build_report({"/camera/cam1/image_raw": audit})
    topic = report["topics"]["/camera/cam1/image_raw"]

    assert topic["header_regressions"] == 1
    assert topic["worst_header_gap_s"] is None
    assert topic["frame_ids"] == {"front_cam": 1, "rear_cam": 1}
    assert topic["failures"] == {"missing": False, "wrong_type": 0, "wrong_frame": 1}
    assert report["ok"] is False


def test_two_samples_report_gap_and_repeated_stamp_fails():
    audits = new_audits()
    for item in audits.values():
        for t in (NS, 2 * NS):
            item.add(type_ok=True, frame_id=item.expected_frame, header_ns=t, receive_ns=t)
        assert item.report()["worst_header_gap_s"] == 1
    assert build_report(audits)["ok"]
    item.add(type_ok=True, frame_id=item.expected_frame, header_ns=t, receive_ns=t + 1)
    assert not build_report(audits)["ok"]


def test_missing_topics_and_wrong_types_are_reported():
    audits = new_audits()
    audits["/camera/cam1/image_raw"].add(type_ok=False, frame_id="", header_ns=None, receive_ns=NS)

    report = build_report(audits)
    front = report["topics"]["/camera/cam1/image_raw"]
    rear = report["topics"]["/camera/sync/cam2/image_raw"]

    assert front["count"] == 1
    assert front["failures"] == {"missing": False, "wrong_type": 1, "wrong_frame": 0}
    assert front["header_rate_hz"] is None
    assert rear["failures"]["missing"] is True
    assert report["topics"]["/imu/data"]["failures"]["missing"] is True
    assert report["ok"] is False
