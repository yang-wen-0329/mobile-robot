#!/usr/bin/env python2
# -*- coding: utf-8 -*-
import rospy
from std_msgs.msg import String

HELP = u"""\
[Teleop] 指令：
  w [秒]  -> 直行；不帶秒＝無限跑（用 p 停）
  a [秒]  -> 向左畫弧（已修正對調）
  d [秒]  -> 向右畫弧（已修正對調）
  s [秒]  -> 倒退；不帶秒＝無限跑（用 p 停）
  p       -> 暫停（立刻停止）
  q       -> 離開
"""

def get_input(prompt="> "):
    try:
        return raw_input(prompt)  # Python2
    except NameError:
        return input(prompt)      # Python3

def main():
    rospy.init_node('teleop_keys')
    pub = rospy.Publisher('/drive_cmd', String, queue_size=10)
    rospy.loginfo("teleop_keys 啟動。輸入 'q' 離開；'p' 暫停")
    print(HELP)

    # 對調：使用者按 a -> 寄出 'd'；按 d -> 寄出 'a'
    swap = {'a': 'd', 'd': 'a'}

    while not rospy.is_shutdown():
        try:
            line = get_input("> ").strip()
        except EOFError:
            break
        if not line:
            continue

        toks = line.split()
        key_in = toks[0].lower()

        if key_in not in ['w', 'a', 's', 'd', 'p', 'q']:
            print("指令錯誤，請用 w/a/s/d [+秒] 或 p、q。")
            continue
        if key_in == 'q':
            break
        if key_in == 'p':
            pub.publish(String(data='p'))
            print("已送出: p")
            continue

        # 這裡把方向對調後再送
        key_out = swap.get(key_in, key_in)  # a<->d，其他不變

        if len(toks) == 1:
            cmd = key_out  # 不帶秒：無限跑（由 Arduino 端處理，直到 p）
        else:
            try:
                _ = float(toks[1])  # 簡單驗證
                cmd = "{} {}".format(key_out, toks[1])
            except ValueError:
                print("秒數需為數字，例如 'w 5'。")
                continue

        pub.publish(String(data=cmd))
        print("已送出: {}".format(cmd))

if __name__ == "__main__":
    main()

