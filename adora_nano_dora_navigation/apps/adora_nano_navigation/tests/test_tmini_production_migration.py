from hashlib import sha256
from pathlib import Path

import yaml


APP = Path(__file__).resolve().parents[1]
EXPECTED_NORMALIZED_HASHES = {
    "adora_60cm_odom_test.yml": "84b9cf8b0b62e107f757729c8b0c5c85501420ab5249641b38fb1f995ef2a115",
    "adora_angular_calibration.yml": "095fe2230ae0fd041ab1ed0fa6fe8c2dca11a0999eb1b3ceb87f502155d13973",
    "adora_limited_fov_verify.yml": "b00aeb76945c2bfe73fcc3179461680bdb8d4b845d7a21a4a2a7a52ef08b1644",
    "adora_nano_localization_navigation.yml": "65d12b3d77cb5f57fc3568457e3813e746cf291ee3f0cbd7ac561f2a216cbb7c",
    "adora_nano_mapping.yml": "a221d40db5644916f42c297c1a2faaef0e390b34a02bf7da4bdaeca9da4b7ed3",
    "adora_nano_navigation.yml": "a259ea0dde16cb48a5e818ea208149de666500d9a55335c8614baa3d401e84ee",
    "adora_nano_persistent_navigation.yml": "bb98fc89507355fd32b92a15b397db31669a7a9d26b80d06b6a0b1339efb4b29",
    "adora_nano_slam_navigation.yml": "f2edcb05c57651e0cb2f65d2abf4f4907d78cb20dcae2a033c14e3e11994581d",
    "adora_raw_scan_test.yml": "643b1b5f5ef803f0f2ec3a00f00d08766983f17adb1653dd5fe4cd5fd030b13d",
    "localization_keyboard.yml": "0e8a61277b7f281da12a5e5bfe4ddd2a33fa9ed374570195fd289609866cb831",
    "localization_readonly.yml": "f0b92c1c5916df5b65ef64191a6849966ca14c50aba8a3960fa30e6c269923d5",
    "localization_verify.yml": "d41f144d13ab18794741fa0fa011edd02f826cef67d6f32a9e3ab137bd3144e0",
}
NEW_BINARY = "../../driver/ydlidar_tmini_dora_node/build/ydlidar_tmini_dora_node"
NEW_SERIAL = "/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0"


def test_only_lidar_binary_and_serial_change_in_production_flows():
    assert (APP / "adora_nano_mapping.yml").is_file()
    assert (APP / "localization_keyboard.yml").is_file()
    assert (APP / "adora_nano_persistent_navigation.yml").is_file()
    assert (APP / "waypoints.yaml").is_file()

    for filename, expected_hash in EXPECTED_NORMALIZED_HASHES.items():
        path = APP / filename
        text = path.read_text()
        dataflow = yaml.safe_load(text)
        lidar = next(node for node in dataflow["nodes"] if node["id"] == "ms200")
        assert lidar["path"] == NEW_BINARY, filename
        assert lidar["env"]["SERIAL_PORT"] == NEW_SERIAL, filename
        assert lidar["outputs"] == ["LaserScan"], filename

        normalized = text.replace(NEW_BINARY, "<LIDAR_BINARY>").replace(
            NEW_SERIAL, "<LIDAR_SERIAL>"
        )
        assert sha256(normalized.encode()).hexdigest() == expected_hash, filename

    for filename in (
        "adora_nano_mapping.yml",
        "localization_keyboard.yml",
        "adora_nano_persistent_navigation.yml",
    ):
        assert "ms200_keyboard_map" in (APP / filename).read_text(), filename
