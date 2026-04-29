#!/home/epaicar/archiconda3/envs/unet/bin/python3
import cv2
import numpy as np
import time
import threading
from queue import Queue
import rospy
from std_msgs.msg import String

processing_queue = Queue(maxsize=1)
stop_thread = False
last_processed_frame = None
last_binary_frame = None

frame_count = 0
fps = 0.0
start_time = time.time()

history_frames = []
MAX_HISTORY_FRAMES = 2

angle_history = []
ANGLE_HISTORY_SIZE = 5

stop = 0
arrived = False
enter = 0
jinru = 0
temp = 0
temp1 = 0
aaa = 0
bbb = 0
ccc = 0
ddd = 0
yuanhuan_stop_global = 0
over = 0
time1 = 0.0
time2 = 0
time3 = 0
time5 = time.time()
fangxiang_l = 0
fangxiang_r = 0
a = 0

# è???±?á?′?′￠?óê?μ?μ?yolosign?úèY
yolosign_content = ""
sign = ""
area = ""
# CLAHEoíD?ì??§?úo?
clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))

# 3μμà??2?êy
actual_lane_width = 100
last_left = [0, 0, 0]
last_right = [0, 0, 0]
lane_center_history = []
LANE_CENTER_HISTORY_SIZE = 5


def yolosign_callback(msg):
    global yolosign_content, sign, stop, time1, aaa, ccc, area, ddd, a
    yolosign_content = msg.data.strip()
    sign_lines = yolosign_content.split('\n')
    sign = sign_lines[0] if len(sign_lines) > 0 else ""
    area_str = sign_lines[1] if len(sign_lines) > 1 else ""
    try:
        area_int = int(area_str)
    except ValueError:
        area_int = 0
    if sign == '3':
        aaa = 1
    if sign == '4':
        stop = 2
        ddd = 1
    if sign == '6' and stop != 3:
        stop = 3
        time1 = time.time()

    if sign == '8':
        stop = 4
    # if (sign == '5' and area_int > 6800) :
    #     ccc = time.time()


def smooth_lane_center(new_center):
    """????3μμà?DD?μ?"""
    global lane_center_history

    lane_center_history.append(new_center)

    if len(lane_center_history) > LANE_CENTER_HISTORY_SIZE:
        lane_center_history.pop(0)

    if len(lane_center_history) > 0:
        smoothed_center = sum(lane_center_history) / len(lane_center_history)
        return smoothed_center
    else:
        return new_center


def detect_red_lanes(img):
    """?ì2aí????Dμ?oìé?3μμà??"""
    try:
        # 1. ??é?????×a?? - ′óBGRμ?LAB
        lab = cv2.cvtColor(img, cv2.COLOR_BGR2LAB)
        l, a, b = cv2.split(lab)

        # ó|ó?CLAHE??????±è?è
        l = clahe.apply(l)

        lab = cv2.merge((l, a, b))
        img_norm = cv2.cvtColor(lab, cv2.COLOR_LAB2BGR)

        # 2. ?¨ò?oìé??D?μ·??§
        lower_red1 = np.array([0, 100, 100])
        upper_red1 = np.array([10, 255, 255])
        lower_red2 = np.array([170, 100, 100])
        upper_red2 = np.array([180, 255, 255])

        # 3. ×a??μ?HSV??é?????
        hsv = cv2.cvtColor(img_norm, cv2.COLOR_BGR2HSV)

        # 4. ′′?¨oìé??ú??￡¨á???·??§￡?
        mask1 = cv2.inRange(hsv, lower_red1, upper_red1)
        mask2 = cv2.inRange(hsv, lower_red2, upper_red2)
        mask = cv2.bitwise_or(mask1, mask2)

        mask = cv2.GaussianBlur(mask, (3, 3), 0)

        # 6. D?ì??§2ù×÷
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=1)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=2)

        # 7. á?í¨??óò·???
        num_labels, labels, stats, centroids = cv2.connectedComponentsWithStats(mask, connectivity=8)
        cleaned_mask = np.zeros_like(mask)

        min_area_threshold = 2000

        for i in range(1, num_labels):
            area = stats[i, cv2.CC_STAT_AREA]
            if area > min_area_threshold:
                cleaned_mask[labels == i] = 255

        # 2???í???￡???1?×￠μ×2???óò
        height = cleaned_mask.shape[0]
        crop_top = (height // 10)
        cropped_mask = cleaned_mask.copy()
        cropped_mask[:crop_top, :] = 0

        return cropped_mask

    except Exception as e:
        print(f"Error in detect_red_lanes: {str(e)}")
        return None


def detect_yellow_lanes(img, min_area):
    """?ì2a??é?3μμà??"""
    try:
        # DT?′??é?????×a??′í?ó
        lab = cv2.cvtColor(img, cv2.COLOR_BGR2LAB)
        l, a, b = cv2.split(lab)

        l = clahe.apply(l)

        lab = cv2.merge((l, a, b))
        img_norm = cv2.cvtColor(lab, cv2.COLOR_LAB2BGR)

        lower_yellow = np.array([22, 60, 60])
        upper_yellow = np.array([35, 255, 255])

        hsv = cv2.cvtColor(img_norm, cv2.COLOR_BGR2HSV)

        mask = cv2.inRange(hsv, lower_yellow, upper_yellow)
        mask = cv2.GaussianBlur(mask, (3, 3), 0)

        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=1)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=2)

        num_labels, labels, stats, centroids = cv2.connectedComponentsWithStats(mask, connectivity=8)
        cleaned_mask = np.zeros_like(mask)

        min_area_threshold = min_area

        for i in range(1, num_labels):
            area = stats[i, cv2.CC_STAT_AREA]
            if area > min_area_threshold:
                cleaned_mask[labels == i] = 255

        height = cleaned_mask.shape[0]
        crop_top = height // 3
        cropped_mask = cleaned_mask.copy()
        cropped_mask[:crop_top, :] = 0

        return cropped_mask

    except Exception as e:
        print(f"Error in detect_yellow_lanes: {str(e)}")
        return None


def detect_white_lanes(img, min_area):
    """????|¨??3|¨?|¨??§?è????§?2ao?￡¤?§oy?¨o??§????￡¤D???§1"""
    try:
        # 1. ?§a?????¨¨??|?§?è?§a - ???§|?§??1a???§?????§?
        lab = cv2.cvtColor(img, cv2.COLOR_BGR2LAB)
        l, a, b = cv2.split(lab)

        # ?§o1?§????¨¨???????ì|¨??CLAHE????§?
        l = clahe.apply(l)

        lab = cv2.merge((l, a, b))
        img_norm = cv2.cvtColor(lab, cv2.COLOR_LAB2BGR)

        # 2. ??§1???§?§??è|¨?????§|???è???¨?
        lower_yellow = np.array([0, 0, 200])
        upper_yellow = np.array([100, 30, 255])

        # 3. ?¨￠a??|¨??HSV???§|?????
        hsv = cv2.cvtColor(img_norm, cv2.COLOR_BGR2HSV)

        # 4. ???????ì???§|???§2??
        mask = cv2.inRange(hsv, lower_yellow, upper_yellow)

        mask = cv2.GaussianBlur(mask, (3, 3), 0)  # ??D?o????§?D?

        # 6. D??§????¨?2?§???¨￠?? - ?§o1?§????¨¨???????ì|¨??o?
        # ??§?§?a?????§?§?ê?è3yD???|¨??
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=1)  # ???§|?§??|¨??§1???§2????§oy
        # ??§???¨¤??????§?é???§?3|¨?|¨??§?è??
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=2)  # ???§|?§??|¨??§1???§2????§oy

        # 7. ?§?é??§a??ì???§??§????è??? - ?§??§a??§???§||¨?????|¨???D?|¨??????t?|¨???￡¤
        num_labels, labels, stats, centroids = cv2.connectedComponentsWithStats(mask, connectivity=8)
        cleaned_mask = np.zeros_like(mask)

        # ??§||¨?????|¨???D?|¨?2??§oy?¨o??ì?????¨o?
        min_area_threshold = min_area  # ??§|?§?????§???YD?§?§?§??a|¨??????a???|¨?

        for i in range(1, num_labels):
            area = stats[i, cv2.CC_STAT_AREA]
            # ???§?D|¨??¨¤???y???§??§??§2?D?|¨??§o?¨¤2???DD?t?|¨???￡¤
            if area > min_area_threshold:
                cleaned_mask[labels == i] = 255

        # 2????§a????¨o????¨¤?¨o?§?é?|¨??¨￠2?2/32???è?
        height = cleaned_mask.shape[0]
        crop_top = (height // 3)
        cropped_mask = cleaned_mask.copy()
        cropped_mask[:crop_top, :] = 0

        return cropped_mask

    except Exception as e:
        print(f"Error in detect_yellow_lanes: {str(e)}")
        return None


def judge_baixian(hsv_binary, AREA_THRESHOLD):
    # AREA_THRESHOLD = 4300
    area = cv2.countNonZero(hsv_binary)
    if area > AREA_THRESHOLD:
        return True
    else:
        return False


def stabilize_lane_detection(binary_img):
    """?è?¨3μμà?ì2a"""
    global history_frames

    history_frames.append(binary_img)

    if len(history_frames) > MAX_HISTORY_FRAMES:
        history_frames.pop(0)

    if len(history_frames) < 2:
        return binary_img

    avg_frame = np.zeros(binary_img.shape, dtype=np.float32)

    for frame in history_frames:
        float_frame = frame.astype(np.float32) / 255.0
        avg_frame += float_frame

    avg_frame /= len(history_frames)

    avg_frame = (avg_frame * 255).astype(np.uint8)
    _, avg_frame = cv2.threshold(avg_frame, 128, 255, cv2.THRESH_BINARY)

    return avg_frame


def search_new_center_point_l(before_center_point, binary_image):
    height, width = binary_image.shape

    seed_l = [[0, 1], [1, 1], [1, 0], [1, -1], [0, -1], [-1, -1], [-1, 0], [-1, 1]]
    before_around = [[before_center_point[0] + dx, before_center_point[1] + dy] for dx, dy in seed_l]
    for i in range(8):
        current = before_around[i]
        next_idx = (i + 1) % 8
        next_point = before_around[next_idx]
        if (0 <= current[1] < height and 0 <= current[0] < width and
                0 <= next_point[1] < height and 0 <= next_point[0] < width):
            if (binary_image[current[1]][current[0]] < 30 and
                    binary_image[next_point[1]][next_point[0]] > 230):
                return next_point, (i + 1)
    return None, None


def search_new_center_point_r(before_center_point, binary_image):
    height, width = binary_image.shape

    seed_r = [[0, 1], [-1, 1], [-1, 0], [-1, -1], [0, -1], [1, -1], [1, 0], [1, 1]]
    before_around = [[before_center_point[0] + dx, before_center_point[1] + dy] for dx, dy in seed_r]
    for i in range(8):
        current = before_around[i]
        next_idx = (i + 1) % 8
        next_point = before_around[next_idx]
        if (0 <= current[1] < height and 0 <= current[0] < width and
                0 <= next_point[1] < height and 0 <= next_point[0] < width):
            if (binary_image[current[1]][current[0]] < 30 and
                    binary_image[next_point[1]][next_point[0]] > 230):
                return next_point, (i + 1)
    return None, None


def search_start_point(binary_img):
    if binary_img is None:
        return None, None
    height, width = binary_img.shape
    step = 5

    left_point = None
    right_point = None

    start_y = min(height - 1, height - 1)
    end_y = max(0, height - 50)

    for y in range(start_y, end_y, -step):
        row = binary_img[y, :]

        if not left_point:
            current_left = None
            for x in range(width // 2, 0, -1):
                if row[x] > 220:
                    current_left = [x, y]
                    break
            if current_left:
                left_point = current_left

        if not right_point:
            current_right = None
            for x in range(width // 2, width):
                if row[x] > 220:
                    current_right = [x, y]
                    break
            if current_right:
                right_point = current_right

        if left_point and right_point:
            return left_point, right_point

    return left_point, right_point


def fit_lane_curves(binary_img, find_point_l, find_point_r):
    left_lane_exists = 0
    right_lane_exists = 0
    left_fit = [0, 0, 0]
    right_fit = [0, 0, 0]
    min_point_count = 50

    if len(find_point_l) >= min_point_count:
        left_x = np.array([point[0] for point in find_point_l], dtype=np.float32)
        left_y = np.array([point[1] for point in find_point_l], dtype=np.float32)
        left_fit = np.polyfit(left_y, left_x, 2)
        left_lane_exists = 1

    if len(find_point_r) >= min_point_count:
        right_x = np.array([point[0] for point in find_point_r], dtype=np.float32)
        right_y = np.array([point[1] for point in find_point_r], dtype=np.float32)
        right_fit = np.polyfit(right_y, right_x, 2)
        right_lane_exists = 1

    return left_lane_exists, right_lane_exists, left_fit, right_fit


def ercihua(anglex):
    anglemax = 48
    if abs(anglex) <= anglemax:
        return anglex
    elif anglex > anglemax:
        return anglemax
    else:
        return -anglemax


def angle(binary_img, original_img, kebian, piancha0, piancha1, zuizhong):
    if zuizhong == 0:
        angle = 0
        count = 0
        yuanhuan_stop = 0
        # 1??¨12?¨oy|ì????
        mid = 80
        left_piancha = 30  # 42?2×ó??
        right_piancha = 240  # 240 ?2ó???

        # |ì??¨???¨2???ao?o?￥¨oy
        _, _, find_point_l, find_point_r = find_lane_points(binary_img, original_img)
        left_existence, right_existence, left, right = fit_lane_curves(binary_img, find_point_l, find_point_r)

        bottom_y = int(binary_img.shape[0] / 2)
        if left_existence == 1 and right_existence == 1:
            bottom_x_left = int(left[0] * (bottom_y ** 2) + left[1] * bottom_y + left[2])
            bottom_x_right = int(right[0] * (bottom_y ** 2) + right[1] * bottom_y + right[2])
            angle = int(((bottom_x_left / 2 + bottom_x_right / 2) / 2)) - mid
            count = 1
            yuanhuan_stop = 2

        elif left_existence == 0 and right_existence == 0:
            angle = kebian
            count = 0
            yuanhuan_stop = 1
            print('\033[31m no lines \033[0m')
        else:
            # ?°óò??
            if left_existence == 0:
                bottom_x_right = int((right[0] * (bottom_y ** 2) + right[1] * bottom_y + right[2]))
                angle = int(bottom_x_right / 2) - right_piancha + piancha0
                count = 1
                yuanhuan_stop = 4

            # ?°×ó??
            elif right_existence == 0:
                bottom_x_left = int((left[0] * (bottom_y ** 2) + left[1] * bottom_y + left[2]))
                angle = int(bottom_x_left / 2) - left_piancha + piancha1
                count = 1
                yuanhuan_stop = 3

        # ??¨°¨??????¨2?à¨o??o¨a?-¨o????¨¨
        print('left_existence:' + str(left_existence), 'right_existence:' + str(right_existence))
        print('angle:' + str(angle))

        if count == 1:
            angle = ercihua(angle)
            count = 0

        return angle, yuanhuan_stop, None
    elif zuizhong == 1:
        angle = 0
        count = 0
        yuanhuan_stop = 0
        # 1??ü2?êyμ÷??
        mid = 80
        left_piancha = 30  # 42巡左线
        right_piancha = 240  # 240 巡游线

        _, _, find_point_l, find_point_r = find_lane_points(binary_img, original_img)
        left_existence, right_existence, left, right = fit_lane_curves(binary_img, find_point_l, find_point_r)

        bottom_y = int(binary_img.shape[0] / 2)
        if left_existence == 1 and right_existence == 1:
            bottom_x_left = int(left[0] * (bottom_y ** 2) + left[1] * bottom_y + left[2])
            bottom_x_right = int(right[0] * (bottom_y ** 2) + right[1] * bottom_y + right[2])
            angle = int(((bottom_x_left / 2 + bottom_x_right / 2) / 2)) - mid
            count = 1
            yuanhuan_stop = 2

        elif left_existence == 0 and right_existence == 0:
            angle = kebian
            count = 0
            yuanhuan_stop = 1
            print('\033[31m no lines \033[0m')
        else:
            # ?°óò??
            if left_existence == 0:
                bottom_x_right = int((right[0] * (bottom_y ** 2) + right[1] * bottom_y + right[2]))
                angle = int(bottom_x_right / 2) - right_piancha + piancha0
                count = 1
                yuanhuan_stop = 4

            # ?°×ó??
            elif right_existence == 0:
                angle = piancha1
                count = 1
                yuanhuan_stop = 3

        return angle, yuanhuan_stop, None
    elif zuizhong == 2:
        angle = 0
        count = 0
        yuanhuan_stop = 0
        # 1??ü2?êyμ÷??
        mid = 80
        left_piancha = 30  # 42巡左线
        right_piancha = 240  # 240 巡游线

        _, _, find_point_l, find_point_r = find_lane_points(binary_img, original_img)
        left_existence, right_existence, left, right = fit_lane_curves(binary_img, find_point_l, find_point_r)

        bottom_y = int(binary_img.shape[0] / 2)
        if left_existence == 1 and right_existence == 1:
            bottom_x_left = int(left[0] * (bottom_y ** 2) + left[1] * bottom_y + left[2])
            bottom_x_right = int(right[0] * (bottom_y ** 2) + right[1] * bottom_y + right[2])
            angle = int(((bottom_x_left / 2 + bottom_x_right / 2) / 2)) - mid
            count = 1
            yuanhuan_stop = 2

        elif left_existence == 0 and right_existence == 0:
            angle = kebian
            count = 0
            yuanhuan_stop = 1
            print('\033[31m no lines \033[0m')
        else:
            # ?°óò??
            if left_existence == 0:

                angle = piancha0
                count = 1
                yuanhuan_stop = 4

            # ?°×ó??
            elif right_existence == 0:
                bottom_x_left = int((left[0] * (bottom_y ** 2) + left[1] * bottom_y + left[2]))
                angle = int(bottom_x_left / 2) - left_piancha + piancha1
                count = 1
                yuanhuan_stop = 3
        return angle, yuanhuan_stop, None


def find_lane_points(binary_img, original_img):
    global actual_lane_width, last_left, last_right, fangxiang_l, fangxiang_r

    if binary_img is None:
        return original_img, None, None, None

    height, width = binary_img.shape
    output_img = original_img.copy()
    img = binary_img.copy()
    left_point, right_point = search_start_point(binary_img)
    find_point_l = []
    find_point_r = []
    i = 0
    j = 0

    index_l = None
    index_r = None
    if left_point:
        find_point_l.append(left_point)
    if right_point:
        find_point_r.append(right_point)

    # flag = 50
    flag = 50
    cv2.line(output_img, (50, 0), (50, height), (0, 255, 255), 3)
    while flag > 0:
        if find_point_l and i < len(find_point_l):
            new_center_point_l, index_l = search_new_center_point_l(find_point_l[i], binary_img)
            if new_center_point_l:
                find_point_l.append(new_center_point_l)
                fangxiang_l = index_l
                i += 1

        if find_point_r and j < len(find_point_r):
            new_center_point_r, index_r = search_new_center_point_r(find_point_r[j], binary_img)
            if new_center_point_r:
                find_point_r.append(new_center_point_r)
                fangxiang_r = index_r
                j += 1

        flag -= 1

    if len(find_point_l) > 1:
        left_points = np.array(find_point_l, np.int32)
        left_points = left_points.reshape((-1, 1, 2))
        cv2.polylines(output_img, [left_points], False, (0, 255, 0), 2, cv2.LINE_AA)

    if len(find_point_r) > 1:
        right_points = np.array(find_point_r, np.int32)
        right_points = right_points.reshape((-1, 1, 2))
        cv2.polylines(output_img, [right_points], False, (255, 0, 0), 2, cv2.LINE_AA)

    return output_img, binary_img, find_point_l, find_point_r


# 变道判断红线
def judge_hongxian(hsv_binary, AREA_THRESHOLD):
    # AREA_THRESHOLD = 5500
    red_area = cv2.countNonZero(hsv_binary)
    if red_area > AREA_THRESHOLD:
        return True
    else:
        return False


def judge_huangxian(hsv_binary, AREA_THRESHOLD):
    # AREA_THRESHOLD = 4000
    h, w = hsv_binary.shape[:2]
    zuomian = hsv_binary[:, :w // 2]
    yellow_area = cv2.countNonZero(zuomian)
    if yellow_area > AREA_THRESHOLD:
        return True
    else:
        return False


def red_turn_left(small_frame):
    global red
    hsv_binary = detect_red_lanes(small_frame)
    if hsv_binary is not None:
        angle_red = judge_hongxian(hsv_binary)
        red = hsv_binary
    return angle_red


def processing_thread():
    global stop, arrived, enter, jinru, temp, temp1, yuanhuan_stop_global, over, time1, time2, aaa, time5, bbb
    global time3, ccc, area, ddd
    is_arrive = False
    is_arrive_1 = False
    yuanhuan_stop = 0

    Note = open("/home/epaicar/talos_ws/src/velpub/scripts/note1.txt", mode='w')
    Note.write(str(0))
    Note.close()

    global stop_thread, last_processed_frame, last_binary_frame, fangxiang_r, fangxiang_l

    while not stop_thread:
        if not processing_queue.empty():
            while processing_queue.qsize() > 1:
                processing_queue.get()

            frame = processing_queue.get()
            if frame is None:
                continue

            small_frame = cv2.resize(frame, (320, 240), interpolation=cv2.INTER_NEAREST)
            yellow_binary = None
            red_binary = None
            if stop == 0:
                hsv_binary = detect_yellow_lanes(small_frame, 0)
                # left
                detect_white = detect_white_lanes(small_frame, 2500)
                is_arrive = judge_baixian(detect_white, 2000)
                # right
                # detect_white = detect_white_lanes(small_frame, 1500)
                # is_arrive = judge_baixian(detect_white, 700)
                time3 = time.time() - time5
                if is_arrive == True:
                    stop = 1
                    Note = open("/home/epaicar/talos_ws/src/velpub/scripts/note1.txt", mode='w')
                    Note.write(str(1))
                    Note.close()
                else:
                    stop = 0
                    Note = open("/home/epaicar/talos_ws/src/velpub/scripts/note1.txt", mode='w')
                    Note.write(str(0))
                    Note.close()
            elif stop == 2:
                if ddd == 1:
                    hsv_binary = detect_yellow_lanes(small_frame, 2500)
                else:
                    hsv_binary = detect_yellow_lanes(small_frame, 2200)

            elif stop == 3:
                # hsv_binary = detect_yellow_lanes(small_frame, 5000)
                hsv_binary = detect_yellow_lanes(small_frame, 3500)
                red_binary = detect_red_lanes(small_frame)
            elif stop == 4:
                hsv_binary = detect_yellow_lanes(small_frame, 1700)
                detect_white = detect_white_lanes(small_frame, 0)
                is_arrive_1 = judge_baixian(detect_white, 100)
                if is_arrive_1 == True:
                    over = 1
                    time3 = time.time()
            else:        
                hsv_binary = detect_yellow_lanes(small_frame, 1700)

            if stop == 3:
                if hsv_binary is not None and red_binary is not None:
                    hsv_binary = cv2.bitwise_or(hsv_binary, red_binary)
                elif red_binary is not None and hsv_binary is None:
                    hsv_binary = red_binary

            if hsv_binary is not None:
                stabilized_binary = stabilize_lane_detection(hsv_binary)

                marked_frame, binary_img, _, _ = find_lane_points(stabilized_binary, small_frame)

                if stop == 0:
                    # right
                    # vtherror, _, _ = angle(stabilized_binary, small_frame, 50, 100, 25, 0)
                    # left
                    vtherror, _, _ = angle(stabilized_binary, small_frame, -50, 25, 10, 0)
                # right_wamg
                # WANG vtherror, _, _ = angle(stabilized_binary, small_frame, 50, 110, 25, 0)
                if stop == 1:
                    jiechu_xianzhi = 0
                    vtherror_1, yuanhuan_stop, _ = angle(stabilized_binary, small_frame, 20, 100, 25, 0)
                    vtherror_2, yuanhuan_stop, _ = angle(stabilized_binary, small_frame, 28, 100, 25, 0)
                    if aaa == 1:
                        vtherror = vtherror_2
                    else:
                        vtherror = vtherror_1
                    if jiechu_xianzhi == 0 and yuanhuan_stop == 1 and aaa == 1:
                        Note = open("/home/epaicar/talos_ws/src/velpub/scripts/note1.txt", mode='w')
                        Note.write(str(2))
                        Note.close()
                if stop == 2:
                    jiechu_xianzhi = 0
                    vtherror123, yuanhuan_stop, _ = angle(stabilized_binary, small_frame, 0, 110, 15, 0)
                    vtherror123_jin, _, _ = angle(stabilized_binary, small_frame, 32, 120, 15, 0)
                    if ddd == 1 and -2 <= vtherror123 <= 2:
                        over = 3
                        print("1234556")

                    if ddd == 1:
                        if over == 3:
                            vtherror = 0
                            print("1111111111111111")
                        else:
                            vtherror = vtherror123
                            print("222222222222222")

                    else:
                        vtherror = vtherror123_jin
                        print("33333333333333")

                    if jiechu_xianzhi == 0 and yuanhuan_stop == 1:
                        enter += 1
                    if enter > 3:

                        arrived = judge_huangxian(hsv_binary, 2600)
                        if arrived == True:
                            Note = open("/home/epaicar/talos_ws/src/velpub/scripts/note1.txt", mode='w')
                            Note.write(str(4))
                            Note.close()
                if stop == 3:
                    vtherror_temp, yuanhuan_stop_global, _ = angle(stabilized_binary, small_frame, 0, 100, 5, 0)
                    # temp_huang, _,jieshu = angle(stabilized_binary, small_frame, 9, 100, 25, 1)
                    time2 = time.time() - time1
                    vtherror = vtherror_temp
                    # if  time2 < 2.4:
                    #
                    #     vtherror = 35
                    # elif 2.4 < time2 < 3.9:
                    #     vtherror = -30
                    # elif 5.3 < time2 < 6.8:
                    #     vtherror = -32
                    # elif 6.8 < time2 < 7.8:
                    #     vtherror = 32
                    # else:
                    #     vtherror = vtherror_temp

                    print("time2:", time2)

                    # #elif 3.0<time2 < 3.5:
                    #     #vtherror = 0
                    # else:
                    #     vtherror = vtherror_temp
                if stop == 4:
                    vtherror, yuanhuan_stop_global, _ = angle(stabilized_binary, small_frame, 0, 100, 20, 1)

                Note = open("note.txt", mode='w')
                Note.write(str(vtherror))
                Note.close()

                print('---------------------------')
                print("vtherror:", vtherror)
                print("arrived:", arrived)
                print("-----------------stop:", stop)
                print("fangxiang_l:", fangxiang_l)
                print("fangxiang_r:", fangxiang_r)

                last_processed_frame = marked_frame
                last_binary_frame = stabilized_binary


def update_fps_thread():
    global frame_count, fps, start_time

    while not stop_thread:
        elapsed_time = time.time() - start_time
        if elapsed_time > 0.5:
            fps = frame_count / elapsed_time
            frame_count = 0
            start_time = time.time()
        time.sleep(0.05)


def display_fps(img, fps):
    fps_text = f"FPS: {fps:.1f}"
    cv2.putText(img, fps_text, (10, 25), cv2.FONT_HERSHEY_SIMPLEX,
                0.8, (0, 255, 0), 1, cv2.LINE_AA)
    return img


if __name__ == "__main__":
    # 3?ê??ˉROS?úμ?
    rospy.init_node('lane_detection_node', anonymous=True)
    # ????yolosign?°ìa
    rospy.Subscriber("/yolosign_content", String, yolosign_callback)

    # 1. ′ò?aé???í·
    video = cv2.VideoCapture(0)
    if not video.isOpened():
        print("Failed to open camera. Trying alternate indices...")
        for cam_idx in range(0, 4):
            video = cv2.VideoCapture(cam_idx)
            if video.isOpened():
                print(f"Opened camera at index {cam_idx}")
                break
        if not video.isOpened():
            print("Could not open any camera")
            exit(1)

    # éè??é???í·2?êy
    video.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    video.set(cv2.CAP_PROP_FRAME_WIDTH, 240)
    video.set(cv2.CAP_PROP_FRAME_HEIGHT, 180)
    video.set(cv2.CAP_PROP_FPS, 30)
    video.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25)
    video.set(cv2.CAP_PROP_EXPOSURE, 100)
    video.set(cv2.CAP_PROP_AUTOFOCUS, 0)
    video.set(cv2.CAP_PROP_FOCUS, 50)
    video.set(cv2.CAP_PROP_BUFFERSIZE, 1)

    # 2. ???ˉ′|àí??3ì
    processing_thread = threading.Thread(target=processing_thread)
    processing_thread.daemon = True
    processing_thread.start()

    fps_thread = threading.Thread(target=update_fps_thread)
    fps_thread.daemon = True
    fps_thread.start()
    print("Processing and FPS threads started")

    # 3. ?÷?-?·
    while not rospy.is_shutdown():
        # ?áè???
        for _ in range(2):
            ret, frame = video.read()
            if not ret:
                print("Failed to read frame")
                time.sleep(0.001)
                continue

        frame_count += 1

        # ??ê?FPS
        frame_with_fps = display_fps(frame.copy(), fps)

        # ìí?óμ?′|àí?óáD
        if processing_queue.qsize() < 1:
            processing_queue.put(frame.copy())

        if last_processed_frame is not None:
            marked_with_fps = display_fps(last_processed_frame.copy(), fps)
            cv2.imshow('Lane Detection', marked_with_fps)

        if last_binary_frame is not None:
            binary_with_fps = display_fps(last_binary_frame.copy(), fps)
            cv2.imshow('HSV Yellow Detection', binary_with_fps)

        # ′|àíROS??μ÷
        time.sleep(0.01)

        # ?ì2éí?3?
        if cv2.waitKey(1) & 0xFF == ord('q'):
            print("Exit requested")
            stop_thread = True
            break

    # 4. ??àí×ê?′
    stop_thread = True
    processing_queue.put(None)
    video.release()
    cv2.destroyAllWindows()
    print("Program terminated")
