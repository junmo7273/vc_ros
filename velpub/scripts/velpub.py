#!/usr/bin/python
# -*- coding: utf-8 -*-

from geometry_msgs.msg import Twist
from std_msgs.msg import String
import os
import rospy
import time
import subprocess
import threading  # ¨¬¨ª?¨®??3¨¬?¡ì3?

current_state = 0
a = 0
b = 0
c = 0
d = 0
e = 0
f = 1
h = 0
i = 0
g = 0
stop_start_time = 0.0
stop_duration = 1.0
cooldown_duration = 5.0
last_stop_completed = 0.0
leng = 1.0
time1 = 0.0
time2 = 1.0
time10 = 0.0
time11 = 0.0
time12 = 0.0
time14 = 0.0
time20 = 0.0
sign_publisher = None
last_sign = ""
alarm_process = None
interrupted = False
saved_state = 0
last_play_time = 0.0  # ????¡Á?o¨®2£¤¡¤?¨º¡À??
play_cooldown = 5.0   # 2£¤¡¤?¨¤?¨¨¡ä¨º¡À??¡ê¡§??¡ê?

def play_alarm():
    global last_play_time
    current_time = time.time()
    # ?¨¬2¨¦¨º?¡¤??¨²¨¤?¨¨¡ä¨º¡À???¨²
    if current_time - last_play_time >= play_cooldown:
        try:
            # ¨º1¨®???3¨¬¨°¨¬2?2£¤¡¤?¨°??¦Ì
            def play_sound():
                try:
                    # ¨º1¨®??¦Ì¨ª3?¨¹¨¢?2£¤¡¤?¨°??¦Ì¡ê?¡À¨¹?a¡Á¨¨¨¨?
                    os.system('mpg123 -q /home/epaicar/talos_ws/src/yuyin/zhuyi.mp3 &')
                except Exception as e:
                    rospy.logerr("2£¤¡¤?¨¦¨´¨°?¨º¡ì¡ã¨¹: %s", str(e))
            
            # ¡ä¡ä?¡§2¡é???¡¥??3¨¬
            sound_thread = threading.Thread(target=play_sound)
            sound_thread.daemon = True  # ¨¦¨¨???a¨º??¡è??3¨¬
            sound_thread.start()
            
            last_play_time = current_time
            rospy.loginfo("?a¨º?2£¤¡¤??¡¥¡À¡§¨¦¨´¨°?")
        except Exception as e:
            rospy.logerr("¡ä¡ä?¡§2£¤¡¤???3¨¬¨º¡ì¡ã¨¹: %s", str(e))

def callback(msg_old):
    global current_state, stop_start_time, last_stop_completed, a, b, c, d, e, f, h,i,g,leng, time1, time2, time10, sign_publisher
    global  time11,time12, time14, last_sign, alarm_process, time20, interrupted, saved_state, last_play_time

    white_lanes = 0
    timenow = time.time()
    pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
    msg = Twist()

    try:
        with open("/home/epaicar/talos_ws/src/velpub/scripts/note1.txt", "r") as Note:
            white_lanes_str = Note.readline().strip()
            white_lanes = int(white_lanes_str) if white_lanes_str.isdigit() else 0
    except (IOError, ValueError):
        white_lanes = 0
        rospy.logwarn("Warning: Failed to read/convert white_lanes")

    sign_content = ""
    sign = ""
    area_str = ""  # ???a¡Á?¡¤?¡ä?¡À?¨¢?
    area = 0.0     # ??¦Ì?¨ºy¡À?¨¢?
    try:
        with open(
                '/opt/nvidia/deepstream/deepstream-6.0/sources/DeepStream-Yolo/nvdsinfer_custom_impl_Yolo/yolosign.txt',
                'r') as txt:
            sign_content = txt.read().strip()
            sign_lines = sign_content.split('\n')
            sign = sign_lines[0] if len(sign_lines) > 0 else ""
            area_str = sign_lines[1] if len(sign_lines) > 1 else ""
            
            # ¡ã2¨¨?¦Ì???area_str¡Áa???a??¦Ì?¨ºy
            try:
                area = float(area_str) if area_str.strip() != "" else 0.0
            except ValueError:
                area = 0.0
                rospy.logwarn("Warning: Failed to convert area to float: '%s'", area_str)

        if sign_publisher:
            sign_msg = String()
            sign_msg.data = sign_content
            sign_publisher.publish(sign_msg)
    except IOError:
        rospy.logwarn("Warning: Failed to read yolosign.txt")

    rospy.loginfo("Published yolosign content: %s", sign_content)

    # ¨¬¨ª?¨®¨°??¦Ì2£¤¡¤????- - ¦Ì¡À?¨¬2a¦Ì?sign 8¨º¡À2£¤¡¤?
    if sign == '8' and last_sign != '8':
        play_alarm()
    last_sign = sign

    # DT?¡äarea¡À¨¨???¨º¨¬a - ???¨²area¨º???¦Ì?¨ºy
    if sign == '9' and not interrupted and area >= 4500:
        interrupted = True
        saved_state = current_state
        current_state = -1
        rospy.loginfo("Interrupted by sign '9', saving state: %d", saved_state)

    if interrupted:
        if sign == '10':
            interrupted = False
            current_state = saved_state
            rospy.loginfo("Resuming from interruption, restoring state: %d", current_state)
        else:
            msg.linear.x = 0
            msg.angular.z = 0
            pub.publish(msg)
            return

    if current_state == 0:
        msg.linear.x = msg_old.linear.x * 1.3
        msg.angular.z = msg_old.angular.z  * 1.1
        pub.publish(msg)

        if white_lanes == 1 and timenow - last_stop_completed > cooldown_duration:
            current_state = 1
            stop_start_time = timenow
            rospy.loginfo("Triggered white_lanes==1, entering stop phase")
        return

    if current_state == 1:
        elapsed_stop_time = timenow - stop_start_time
        if elapsed_stop_time < stop_duration:
            msg.linear.x = 0
            msg.angular.z = 0
            pub.publish(msg)

        else:
            current_state = 2
            last_stop_completed = timenow
            rospy.loginfo("Stop duration finished, waiting for white_lanes==1 again")
        return

    if current_state == 2:
        if white_lanes == 1:
            msg.linear.x = msg_old.linear.x * 1.5
            msg.angular.z = msg_old.angular.z * 1.2
            pub.publish(msg)
            rospy.loginfo("white_lanes==1 again, 1.8x speed running continuously")
        else:
            msg.linear.x = msg_old.linear.x * 1
            msg.angular.z = msg_old.angular.z * 1
            pub.publish(msg)

        if sign == '3' and area > 600:
            c += 1
        if c > 3:
            current_state = 3
            e = 1
            rospy.loginfo("Triggered sign==0, e=1, waiting for white_lanes==2")
        return

    if current_state == 3 :
        msg.linear.x = msg_old.linear.x * 1.8
        msg.angular.z = msg_old.angular.z * 1.2
        pub.publish(msg)

        if white_lanes == 2:	
            current_state = 4
            rospy.loginfo("Triggered white_lanes==2, entering 1x speed phase")
        return

    if current_state == 4:
        if white_lanes == 2 and e == 1:
            msg.linear.x = msg_old.linear.x * 1
            msg.angular.z = msg_old.angular.z * 0.8 #1.0
            pub.publish(msg)
            rospy.loginfo("white_lanes==2, 1x speed running continuously")
        else:
            msg.linear.x = msg_old.linear.x * 1
            msg.angular.z = msg_old.angular.z * 1
            pub.publish(msg)

        if sign == '4':
            current_state = 5
            f = 1
            rospy.loginfo("Triggered sign==6, entering 1.8x speed phase")
        return

    if current_state == 5:
       if (sign == '5' and area > 10000):
            a += 1
       if a > 10:
            msg.linear.x =msg_old.linear.x*0.5
            msg.angular.z = msg_old.angular.z * 1
            pub.publish(msg)
       else:
            msg.linear.x = msg_old.linear.x * 1.8
            msg.angular.z = msg_old.angular.z * 1.6
            pub.publish(msg)

       print("sign==6, 1.8x speed running continuously")

       if white_lanes == 4 and f == 1:
            current_state = 6
            f = 0
            last_stop_completed = timenow
            # if sign=='5' and area>3700:

            print("Triggered white_lanes==4, entering stop phase")


    if current_state == 6:
        msg.linear.x = 0
        msg.angular.z = 0
        pub.publish(msg)
        print("white_lanes==4, stopping running continuously")

        if sign == '6':
            current_state = 7
            time10 = timenow
            print("Triggered sign==2, entering 1.8x speed phase")
        return

    if current_state == 7:
        time11 = timenow - time10
        msg.linear.x = msg_old.linear.x * 1.5
        msg.angular.z = msg_old.angular.z * 1.1 #1.5
        pub.publish(msg)
        
        # DT?¡äarea¡À¨¨???¨º¨¬a - ???¨²area¨º???¦Ì?¨ºy
        #if sign == '8' and (2000 < float(area)) and h == 0:
        if sign == '8' and (1800 < float(area)) and h == 0:
            b += 1
        if b > 7:
            current_state = 8
            time14 = timenow
            h = 1

        # if time11<0.5:
        #     msg.linear.x = msg_old.linear.x * 1.0
        #     msg.angular.z = msg_old.angular.z * 1.3
        #     pub.publish(msg)
        #
        # if 0.5<time11 < 2.6:
        #     msg.linear.x = msg_old.linear.x * 1.8
        #     msg.angular.z = msg_old.angular.z * 1.5
        #     pub.publish(msg)
        #
        # elif 2.6 < time11 < 3.5:
        #     msg.linear.x =  msg_old.linear.x*1.2
        #     msg.angular.z = 2.0
        #     pub.publish(msg)
        #     print("1111111111111111111111111111111111111111111111111111")
        # elif 3.5 < time11 < 5.5:
        #     msg.linear.x = msg_old.linear.x*1.5
        #     msg.angular.z = msg_old.angular.z*1.7
        #     pub.publish(msg)
        # elif 5.5 < time11 < 6.5:
        #     msg.linear.x = 0
        #     msg.angular.z = 1.5
        #     pub.publish(msg)
        # elif 6.5 < time11 < 7.5:
        #     msg.linear.x = msg_old.linear.x
        #     msg.angular.z = msg_old.angular.z
        #     pub.publish(msg)
        # elif 7.5 < time11 < 8.5:
        #     msg.linear.x = 0
        #     msg.angular.z = -1.6
        #     pub.publish(msg)
        # else:
        #
        #     if sign == '8'    and area > 4000 and h==0:
        #         time12 = timenow
        #         h = 1
        #     elif 0 < timenow - time12 < 10:
        #         msg.linear.x = 0
        #         msg.angular.z = 0
        #         pub.publish(msg)
        #     else:
        #         msg.linear.x = msg_old.linear.x * 1.5
        #         msg.angular.z = msg_old.angular.z * 1.7
        #         pub.publish(msg)
    if current_state == 8:
        time15 = timenow - time14
        print("time15: %s" % time15)
        print("area_8: %s" % area)
        if time15 < 1.0:
            msg.linear.x = 0.25
            msg.angular.z = 1.3
            # msg.linear.x = 0
            # msg.angular.z = 0
            pub.publish(msg)
            print("1234566")
        elif 4.2 < time15 < 5.5:
            msg.linear.x = 0
            msg.angular.z = 0.8
            pub.publish(msg)
        else:
            msg.linear.x = msg_old.linear.x * 1.2
            msg.angular.z = msg_old.angular.z * 1.2 #1.5

            pub.publish(msg)
   
        # DT?¡äarea¡À¨¨???¨º¨¬a - ???¨²area¨º???¦Ì?¨ºy
        if h == 1 and sign == '0' and area > 2500:

            current_state = 9
        return

    if current_state == 9:
        rospy.loginfo("area_10: %s", area)
        msg.linear.x = 0
        msg.angular.z = 0
        pub.publish(msg)

def subscriber():
    global sign_publisher
    rospy.init_node('veltalker', anonymous=True)
    sign_publisher = rospy.Publisher('/yolosign_content', String, queue_size=10)
    sub = rospy.Subscriber('/cmd_vel_1', Twist, callback)
    rospy.spin()

if __name__ == '__main__':
    try:
        subscriber()
    except rospy.ROSInterruptException:
        if alarm_process and alarm_process.poll() is None:
            alarm_process.terminate()
