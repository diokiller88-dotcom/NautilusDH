from pathlib import Path

from ament_index_python.packages import get_package_share_directory


def test_installed_data_layout_and_pcd_header():
    share = Path(get_package_share_directory("data"))
    pcd = share / "pcd" / "1.pcd"

    assert pcd.is_file()
    assert pcd.stat().st_size > 0
    header = pcd.read_bytes()[:4096]
    assert b".PCD" in header
    assert b"FIELDS" in header
    assert (share / "occmap").is_dir()
    assert (share / "msg" / "README.md").is_file()
