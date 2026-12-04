import threading

import pyarrow as pa
from dora import Node
from pynput import keyboard

"""键盘输入节点:监听物理键盘按键,以 dora 输出发送。

注:原版 dorobot 的实现依赖旧版 dora 非阻塞的 node.next() 轮询,在新版 dora 上
node.next() 阻塞导致按键永远读不到(见"Always None: False"卡死现象)。
改为双线程:主线程跑标准 dora 事件循环处理 STOP,后台线程用 pynput 监听键盘。
"""


def main():
    node = Node()

    def on_press(key):
        try:
            ch = key.char
        except AttributeError:
            return
        if ch is not None:
            node.send_output("char", pa.array([ch]), {"primitive": "text"})
            print("Received key:", ch)

    listener = keyboard.Listener(on_press=on_press)
    listener.start()
    print("[keybord] 键盘监听已启动,按 m / e 触发标定流程")

    for event in node:
        if event["type"] == "STOP":
            break

    listener.stop()


if __name__ == "__main__":
    main()
