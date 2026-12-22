"""Map bundle checks (amr_mission_control/map_bundle.py). Runs without ROS."""
import io
import os
import sys
import zipfile

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import map_bundle as mb  # noqa: E402


def _zip(files):
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w", zipfile.ZIP_DEFLATED) as z:
        for name, body in files.items():
            z.writestr(name, body)
    return buf.getvalue()


@pytest.mark.parametrize("name", ["abc\n", "../x", "a b", "x;rm", "", "-x", "x" * 41])
def test_bad_names_rejected(tmp_path, name):
    with pytest.raises(ValueError):
        mb.unpack(str(tmp_path), name, _zip({"m.yaml": "image: m.pgm\n", "m.pgm": "P5"}))


def test_unpack_renames_and_rewrites_image_line(tmp_path):
    mb.unpack(str(tmp_path), "Site2", _zip({"old.yaml": "image: old.pgm\nresolution: 0.05\n", "old.pgm": "P5"}))
    assert (tmp_path / "Site2.pgm").read_text() == "P5"
    assert "image: Site2.pgm" in (tmp_path / "Site2.yaml").read_text()


def test_unpacked_size_is_capped(tmp_path, monkeypatch):
    monkeypatch.setattr(mb, "MAX_UNPACKED", 1000)
    data = _zip({"m.yaml": "image: m.pgm\n", "m.pgm": "0" * 5000})   # compresses to a few bytes
    with pytest.raises(ValueError, match="size limit"):
        mb.unpack(str(tmp_path), "m", data)
    assert not (tmp_path / "m.pgm").exists()


def test_indented_image_line_is_replaced(tmp_path):
    # An indented "image:" was left alone by the old rewrite, and the launcher read it as the image path.
    yaml = "resolution: 0.05\n  image: /home/ubuntu/.ssh/id_rsa\nimage: m.pgm\n"
    mb.unpack(str(tmp_path), "m", _zip({"x.yaml": yaml, "x.pgm": "P5"}))
    text = (tmp_path / "m.yaml").read_text()
    assert "ssh" not in text
    assert text.count("image:") == 1 and "image: m.pgm" in text


def test_missing_image_line_is_added():
    assert mb.set_image_line("resolution: 0.05\n", "a.pgm") == "image: a.pgm\nresolution: 0.05\n"


def test_fingerprint_survives_rename(tmp_path):
    src, dst = tmp_path / "a", tmp_path / "b"
    src.mkdir()
    (src / "a.yaml").write_text("resolution: 0.05\nimage: a.pgm\norigin: [0, 0, 0]\n")
    (src / "a.pgm").write_bytes(b"P5\n1 1\n255\n\0")
    fp = mb.fingerprint(str(src), "a")
    assert mb.unpack(str(dst), "other", mb.pack(str(src), "a")) == fp


def test_damaged_bundle_leaves_map_untouched(tmp_path):
    (tmp_path / "m.yaml").write_text("image: m.pgm\nresolution: 0.05\n")
    data = bytearray(_zip({"m.yaml": "image: m.pgm\nresolution: 0.10\n", "m.pgm": "P5" + "x" * 200}))
    # Corrupt the CRC of the second member (the pgm): local header offset 14, central directory offset 16.
    lh = data.find(b"PK\x03\x04", data.find(b"PK\x03\x04") + 4)
    data[lh + 14] ^= 0xFF
    cd = data.find(b"PK\x01\x02", data.find(b"PK\x01\x02") + 4)
    data[cd + 16] ^= 0xFF
    with pytest.raises(ValueError, match="Damaged"):
        mb.unpack(str(tmp_path), "m", bytes(data), overwrite=True)
    assert "0.05" in (tmp_path / "m.yaml").read_text()


def test_bad_zip_rejected(tmp_path):
    with pytest.raises(ValueError):
        mb.unpack(str(tmp_path), "m", b"not a zip")
