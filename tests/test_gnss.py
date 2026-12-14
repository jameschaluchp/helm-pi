from helm_pi.gnss import (
    GnssService,
    NtripConfig,
    build_ntrip_request,
    parse_gga,
    parse_rmc,
    verify_nmea_checksum,
)


def _nmea(body: str) -> str:
    chk = 0
    for ch in body:
        chk ^= ord(ch)
    return f"${body}*{chk:02X}"


def test_parse_gga_rtk_fixed_fictional_coords():
    # Fictional coordinates: 00 deg 00.0060 N (0.0001), 000 deg 00.0120 E (0.0002)
    sentence = _nmea("GNGGA,120000.00,0000.0060,N,00000.0120,E,4,18,0.6,12.5,M,0.0,M,1.0,0000")
    assert verify_nmea_checksum(sentence)
    parsed = parse_gga(sentence)
    assert parsed is not None
    assert parsed["fix_quality"] == 4
    assert parsed["rtk_label"] == "RTK Fixed"
    assert parsed["satellites"] == 18
    assert abs(parsed["lat"] - 0.0001) < 1e-6
    assert abs(parsed["lon"] - 0.0002) < 1e-6
    assert parsed["alt_m"] == 12.5


def test_parse_rmc_speed_and_heading():
    sentence = _nmea("GNRMC,120000.00,A,0000.0060,N,00000.0120,E,1.94,135.5,010126,,,R")
    parsed = parse_rmc(sentence)
    assert parsed is not None
    assert abs(parsed["speed_mps"] - 1.0) < 0.02
    assert parsed["heading_deg"] == 135.5


def test_gnss_service_reports_fix_and_expires_when_stale():
    svc = GnssService(port_spec="", ntrip=NtripConfig(), stale_s=5.0)
    gga = _nmea("GNGGA,120000.00,0000.0060,N,00000.0120,E,5,12,0.9,5.0,M,0.0,M,,")
    svc.ingest_nmea(gga, now_mono=100.0, now_ms=100000)

    fresh = svc.snapshot(now_mono=101.0)
    assert fresh["status"] == "fix"
    assert fresh["rtk_label"] == "RTK Float"
    assert fresh["satellites"] == 12

    stale = svc.snapshot(now_mono=106.0)
    assert stale["status"] == "disconnected"
    assert stale["lat"] is None


def test_build_ntrip_request_includes_mount_and_auth():
    cfg = NtripConfig(
        host="caster.example.invalid",
        port=2101,
        mountpoint="/EXAMPLE_BASE",
        user="demo@example.invalid",
        password="secret",
    )
    req = build_ntrip_request(cfg).decode("ascii")
    assert req.startswith("GET /EXAMPLE_BASE HTTP/1.0\r\n")
    assert "Host: caster.example.invalid:2101\r\n" in req
    assert "Authorization: Basic " in req


def test_gsv_tracks_satellites_in_view_while_searching():
    svc = GnssService(port_spec="", ntrip=NtripConfig(), stale_s=5.0)
    gga_no_fix = _nmea("GNGGA,120000.00,,,,,0,00,99.99,,,,,,")
    gpgsv = _nmea("GPGSV,1,1,05,01,40,120,30,02,35,200,28,03,20,080,25,04,15,310,22")
    gagsv = _nmea("GAGSV,1,1,03,11,50,060,32,12,25,180,27,13,10,240,21")
    svc.ingest_nmea(gga_no_fix, now_mono=50.0, now_ms=50000, source="bridge")
    svc.ingest_nmea(gpgsv, now_mono=50.1, now_ms=50100, source="bridge")
    svc.ingest_nmea(gagsv, now_mono=50.2, now_ms=50200, source="bridge")

    snap = svc.snapshot(now_mono=51.0)
    assert snap["status"] == "no_fix"
    assert snap["rtk_label"] == "Searching"
    assert snap["sats_in_view"] == 8
    assert snap["port"] == "bridge"

