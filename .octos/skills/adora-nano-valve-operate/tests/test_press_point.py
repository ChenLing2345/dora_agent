import numpy as np

from valve_task_nodes.press_point import select_press_pixel


def test_right_handle_uses_orange_mid_to_tail_region():
    image = np.zeros((120, 240, 3), dtype=np.uint8)
    image[50:70, 120:200] = (0, 120, 255)  # BGR orange handle
    handle = {
        "bbox": [80, 40, 210, 80],
        "endpoints": [[80, 60], [210, 60]],
        "handle_orientation": "right",
        "centroid_px": [145, 60],
    }

    press = select_press_pixel(image, handle)

    assert press["source"] == "orange_mask"
    assert 160 <= press["press_px"][0] <= 185
    assert 55 <= press["press_px"][1] <= 65


def test_right_handle_falls_back_to_endpoint_tail_side():
    image = np.zeros((120, 240, 3), dtype=np.uint8)
    handle = {
        "bbox": [80, 40, 210, 80],
        "endpoints": [[80, 60], [210, 60]],
        "handle_orientation": "right",
        "centroid_px": [145, 60],
    }

    press = select_press_pixel(image, handle)

    assert press["source"] == "endpoints"
    assert press["press_px"] == [171, 60]


def test_left_handle_falls_back_toward_left_tail():
    image = np.zeros((120, 240, 3), dtype=np.uint8)
    handle = {
        "bbox": [80, 40, 210, 80],
        "endpoints": [[80, 60], [210, 60]],
        "handle_orientation": "left",
        "centroid_px": [145, 60],
    }

    press = select_press_pixel(image, handle)

    assert press["source"] == "endpoints"
    assert press["press_px"] == [119, 60]
