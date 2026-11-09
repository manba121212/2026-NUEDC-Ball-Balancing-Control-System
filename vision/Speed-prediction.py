import network
import multimedia as mm
import _thread
import gc
import image
import os
import time
import uctypes
from machine import TOUCH
from ybUtils.YbUart import YbUart
from libs.YOLO import YOLO11
from media.vencoder import *
from media.sensor import *
from media.display import *
from media.media import *


AP_SSID = "YAHBOOM-K230"
AP_PASSWORD = "12345678"  # The password must contain at least 8 characters.

# Keep the original cold-boot allowance, then wait for the AP interface to
# obtain its local address before starting RTSP.
WIFI_COLD_BOOT_DELAY_SECONDS = 8
AP_START_TIMEOUT_SECONDS = 20

# This must match the file copied to /sdcard.  The current replacement model
# was exported from the 640x640 training run.
KMODEL_NAME = "steel_ball_final_640x320.kmodel"
LABELS = ["steel_ball"]
 # This is the board-verified input for this converted KModel.  Do not infer
 # the runtime shape from the training imgsz alone.
MODEL_INPUT_SIZE = [640, 320]

# Channel 1 is shared by per-frame YOLO and the LCD. Keeping it at the LCD
# image size avoids converting a 1920x1080 frame on every inference.
RGB888P_SIZE = [640, 360]
AI_CHANNEL = CAM_CHN_ID_1
CONFIDENCE_THRESHOLD = 0.35
NMS_THRESHOLD = 0.45

# Keep the board-confirmed RTSP settings unchanged.
RTSP_PORT = 8554
RTSP_SESSION = "live"
VIDEO_WIDTH = 640
VIDEO_HEIGHT = 360
# This is the highest preset currently verified with both RTSP and the
# 1920x1080 AI camera channel active on the Yahboom v1.4.3 firmware.
VIDEO_FPS = 10
VIDEO_BIT_RATE = 500

# LCD displays the same channel 1 RGB frame used by YOLO. It does not bind or
# create another camera channel, so channel 0 remains dedicated to RTSP.
ENABLE_LCD = True
# This is the LCD geometry used by the board-confirmed working program.
LCD_WIDTH = 640
LCD_HEIGHT = 480
LCD_IMAGE_Y = (LCD_HEIGHT - VIDEO_HEIGHT) // 2

# A touch-down point becomes the horizontal coordinate origin. Touch is read
# only once per displayed frame, so it adds no image copy or extra thread.
DEFAULT_ORIGIN_X = VIDEO_WIDTH // 2
TOUCH_POLL_INTERVAL_MS = 50
TOUCH_DEBOUNCE_MS = 180
SHOW_TOUCH_ORIGIN_ON_LCD = True

# Yahboom UART1: GPIO9=TX, GPIO10=RX, 9600 8N1, 3.3V TTL.
UART_BAUDRATE = 115200
UART_SEND_INTERVAL_MS = 20

# Let H.264/RTSP become stable before the first large RGB snapshot. After the
# model loads, run YOLO for every transmitted frame.
INFERENCE_START_DELAY_MS = 3000
INFERENCE_GC_INTERVAL = 10
MAX_CONSECUTIVE_AI_FAILURES = 3
MAX_DRAW_BOXES = 1
BOX_MARGIN = 2
MIN_BOX_SIDE = 6
MAX_BOX_WIDTH = 240
MAX_BOX_HEIGHT = 240
MIN_BOX_ASPECT = 0.50
MAX_BOX_ASPECT = 2.00

# Only accept detections whose center lies inside the horizontal pipe. These
# coordinates use the 640x360 camera image, not the 640x480 LCD canvas.
# Adjust ROI_Y1/ROI_Y2 after checking the yellow guide rectangle on the LCD.
ROI_X1 = 0
ROI_X2 = VIDEO_WIDTH - 1
ROI_Y1 = int(VIDEO_HEIGHT * 0.20)  # 72
ROI_Y2 = int(VIDEO_HEIGHT * 0.75)  # 270
SHOW_ROI_ON_LCD = True
TRACK_MAX_JUMP_PX = 180
TRACK_RESET_FRAMES = 8
FILTER_ALPHA = 0.82

# Predict the ball position slightly ahead to compensate for camera, filtering,
# UART, and controller delay. The estimate is time-based, so it remains stable
# when the actual inference FPS changes.
ENABLE_POSITION_PREDICTION = True
PREDICTION_TIME_MS = 130
PREDICTION_FAST_EXTRA_MS = 40
PREDICTION_FAST_SPEED_PX_PER_S = 300.0
VELOCITY_FILTER_ALPHA = 0.65
VELOCITY_DEADBAND_PX_PER_S = 12.0
# The velocity source uses the current detected center instead of the filtered
# position. A credible sign reversal immediately replaces the old velocity so
# the cyan prediction cursor does not continue in the previous direction.
VELOCITY_REVERSE_THRESHOLD_PX_PER_S = 35.0
VELOCITY_REVERSE_ALPHA = 1.0
VELOCITY_BRAKE_ALPHA = 0.92
MAX_VELOCITY_PX_PER_S = 1800.0
MAX_PREDICTION_OFFSET_PX = 120.0

def horizontal_position(center_x):
    if center_x < VIDEO_WIDTH // 3:
        return "LEFT"
    if center_x > VIDEO_WIDTH * 2 // 3:
        return "RIGHT"
    return "CENTER"


def make_uart_packet(center_x, origin_x):
    """Return the horizontal pixel offset from the selected origin."""
    if center_x is None:
        # Keep the packet numeric so the MSPM0 integer parser accepts it.
        return "[E,X,None]\r\n"
    return "[E,X,{}]\r\n".format(
        center_x - origin_x,
    )


def parse_detection(detection):
    if detection is None or len(detection) < 6:
        return None

    # libs.YOLO commonly returns [class_id, score, x1, y1, x2, y2].
    try:
        class_id = int(detection[0])
        score = float(detection[1])
        x1 = int(detection[2])
        y1 = int(detection[3])
        x2 = int(detection[4])
        y2 = int(detection[5])
        if (
            class_id == 0
            and 0.0 <= score <= 1.0
            and x2 > x1
            and y2 > y1
        ):
            return x1, y1, x2, y2, score
    except Exception:
        pass

    # Also accept [x1, y1, x2, y2, score, class_id].
    try:
        x1 = int(detection[0])
        y1 = int(detection[1])
        x2 = int(detection[2])
        y2 = int(detection[3])
        score = float(detection[4])
        class_id = int(detection[5])
        if (
            class_id == 0
            and 0.0 <= score <= 1.0
            and x2 > x1
            and y2 > y1
        ):
            return x1, y1, x2, y2, score
    except Exception:
        pass

    return None


def extract_boxes(result):
    if result is None:
        return []

    candidates = []

    # Yahboom libs.YOLO returns [boxes, class_ids, scores]. Each box is
    # [x, y, width, height] in display_size coordinates.
    try:
        if len(result) == 3:
            raw_boxes = result[0]
            class_ids = result[1]
            scores = result[2]
            count = min(len(raw_boxes), len(class_ids), len(scores))

            for index in range(count):
                if int(class_ids[index]) != 0:
                    continue

                score = float(scores[index])
                x = int(round(float(raw_boxes[index][0])))
                y = int(round(float(raw_boxes[index][1])))
                width = int(round(float(raw_boxes[index][2])))
                height = int(round(float(raw_boxes[index][3])))
                if not is_ball_shaped_box(width, height):
                    continue

                candidates.append((x, y, x + width, y + height, score))
            return candidates
    except Exception:
        candidates = []

    # Retain compatibility with firmware wrappers that return one row per box.
    for detection in result:
        parsed = parse_detection(detection)
        if parsed is None:
            continue

        width = parsed[2] - parsed[0]
        height = parsed[3] - parsed[1]
        if not is_ball_shaped_box(width, height):
            continue
        candidates.append(parsed)

    return candidates


def is_ball_shaped_box(width, height):
    if width < MIN_BOX_SIDE or height < MIN_BOX_SIDE:
        return False
    if width > MAX_BOX_WIDTH or height > MAX_BOX_HEIGHT:
        return False

    aspect = width / height
    return MIN_BOX_ASPECT <= aspect <= MAX_BOX_ASPECT


def select_tracked_box(boxes, previous_x):
    """Apply ROI and temporal association, returning one stable candidate."""
    best = None
    best_rank = -1000000.0
    fallback = None
    for box in boxes:
        x1, y1, x2, y2, score = box
        width = x2 - x1
        height = y2 - y1
        cx = (x1 + x2) // 2
        cy = (y1 + y2) // 2

        if cx < ROI_X1 or cx > ROI_X2 or cy < ROI_Y1 or cy > ROI_Y2:
            continue

        if fallback is None or score > fallback[4]:
            fallback = box

        if previous_x is None:
            rank = score * 100.0
        else:
            jump = abs(cx - previous_x)
            if jump > TRACK_MAX_JUMP_PX and score < 0.50:
                continue
            rank = score * 100.0 - jump * 0.20

        if rank > best_rank:
            best_rank = rank
            best = box
    # A temporary large jump should not turn a valid detection into NONE.
    # Fall back to the highest-confidence geometrically valid box.
    return best if best is not None else fallback


def draw_tracking_on_rgb(
    img,
    box,
    filtered_x,
    predicted_x,
    x_diff,
):
    """Draw a box and horizontal pixel offset on the LCD RGB frame."""
    if box is not None:
        x1, y1, x2, y2, score = box
        x1 = max(0, min(img.width() - 2, x1 - BOX_MARGIN))
        y1 = max(0, min(img.height() - 2, y1 - BOX_MARGIN))
        x2 = max(2, min(img.width(), x2 + BOX_MARGIN))
        y2 = max(2, min(img.height(), y2 + BOX_MARGIN))
        img.draw_rectangle(x1, y1, x2 - x1, y2 - y1,
                           color=(255, 255, 255), thickness=2)

        cy = (y1 + y2) // 2
        img.draw_line(int(filtered_x) - 8, cy, int(filtered_x) + 8, cy,
                      color=(255, 0, 0), thickness=2)
        img.draw_line(int(filtered_x), cy - 8, int(filtered_x), cy + 8,
                      color=(255, 0, 0), thickness=2)

        # A cyan cross marks the coordinate actually sent over UART.
        if predicted_x is not None:
            predicted_draw_x = int(predicted_x)
            img.draw_line(
                predicted_draw_x - 6,
                cy,
                predicted_draw_x + 6,
                cy,
                color=(0, 255, 255),
                thickness=2,
            )
            img.draw_line(
                predicted_draw_x,
                cy - 6,
                predicted_draw_x,
                cy + 6,
                color=(0, 255, 255),
                thickness=2,
            )
        img.draw_string_advanced(
            max(0, x1), max(0, y1 - 22), 18,
            "PDX:%+d %.2f" % (int(x_diff), score),
            color=(0, 255, 0),
        )


def draw_roi_on_rgb(img):
    """Show the active pipe ROI without changing the RTSP YUV buffer."""
    if not SHOW_ROI_ON_LCD:
        return
    img.draw_rectangle(
        ROI_X1,
        ROI_Y1,
        ROI_X2 - ROI_X1,
        ROI_Y2 - ROI_Y1,
        color=(255, 255, 0),
        thickness=2,
    )


def draw_touch_origin_on_rgb(img, origin_x):
    """Draw the selected X origin without touching the RTSP YUV frame."""
    if not SHOW_TOUCH_ORIGIN_ON_LCD:
        return

    img.draw_line(
        origin_x,
        0,
        origin_x,
        VIDEO_HEIGHT - 1,
        color=(0, 255, 255),
        thickness=2,
    )
    img.draw_string_advanced(
        max(0, min(VIDEO_WIDTH - 100, origin_x + 5)),
        5,
        18,
        "ZERO:%d" % origin_x,
        color=(0, 255, 255),
    )


def print_result_summary(result):
    try:
        if result is None:
            print("[YOLO] no result")
            return

        print("[YOLO] result type:", type(result), "parts:", len(result))
        if len(result) == 0:
            print("[YOLO] empty result")
            return

        if len(result) == 3:
            count = len(result[0])
            print("[YOLO] detection count:", count)
            if count > 0:
                print(
                    "[YOLO] first box/class/score:",
                    result[0][0],
                    result[1][0],
                    result[2][0],
                )
        else:
            print("[YOLO] row count:", len(result))
            if len(result) > 0:
                print("[YOLO] first row:", result[0])
    except Exception as error:
        print("[YOLO] result summary failed:", repr(error))


def draw_boxes_on_yuv(image, boxes):
    image_width = image.width()
    image_height = image.height()

    for parsed in boxes:
        x1, y1, x2, y2, score = parsed
        x1 = max(0, min(image_width - 2, x1 - BOX_MARGIN))
        y1 = max(0, min(image_height - 2, y1 - BOX_MARGIN))
        x2 = max(2, min(image_width, x2 + BOX_MARGIN))
        y2 = max(2, min(image_height, y2 + BOX_MARGIN))

        # YUV420 shares chroma for each 2x2 pixel block. Even coordinates keep
        # the rectangle from contaminating adjacent blocks with green edges.
        x1 &= ~1
        y1 &= ~1
        x2 &= ~1
        y2 &= ~1

        width = x2 - x1
        height = y2 - y1
        if width <= 0 or height <= 0:
            continue

        # The Yahboom RTSP examples only use this four-argument form on a
        # YUV420SP frame. RGB color/thickness arguments corrupt this firmware's
        # encoder buffer, producing vertical smearing and severe stuttering.
        image.draw_rectangle(x1, y1, width, height)


def draw_boxes_on_rgb(image, boxes):
    image_width = image.width()
    image_height = image.height()

    for parsed in boxes:
        x1, y1, x2, y2, score = parsed
        x1 = max(0, min(image_width - 2, x1 - BOX_MARGIN))
        y1 = max(0, min(image_height - 2, y1 - BOX_MARGIN))
        x2 = max(2, min(image_width, x2 + BOX_MARGIN))
        y2 = max(2, min(image_height, y2 + BOX_MARGIN))

        width = x2 - x1
        height = y2 - y1
        if width <= 0 or height <= 0:
            continue

        image.draw_rectangle(
            x1,
            y1,
            width,
            height,
            color=(255, 255, 255),
            thickness=2,
        )


def planar_rgb_to_lcd_image(rgb_array):
    # Sensor channel 1 is CHW planar RGB, while image.RGB888 expects HWC.
    shape = rgb_array.shape
    if len(shape) == 4 and shape[0] == 1:
        channels = shape[1]
        height = shape[2]
        width = shape[3]
    elif len(shape) == 3:
        channels = shape[0]
        height = shape[1]
        width = shape[2]
    else:
        raise RuntimeError("Unexpected RGB planar shape: " + str(shape))

    if channels != 3:
        raise RuntimeError("RGB planar channel count is not 3")

    channel_rows = rgb_array.reshape((channels, height * width))
    pixel_rows = channel_rows.transpose()
    hwc_array = pixel_rows.copy().reshape((height, width, channels))
    lcd_image = image.Image(
        width,
        height,
        image.RGB888,
        alloc=image.ALLOC_REF,
        data=hwc_array,
    )
    return lcd_image, hwc_array


def find_kmodel():
    candidates = (
        "/sdcard/" + KMODEL_NAME,
        "/sdcard/kmodel/" + KMODEL_NAME,
        "/data/" + KMODEL_NAME,
        "/" + KMODEL_NAME,
    )
    for path in candidates:
        try:
            os.stat(path)
            print("Using KModel:", path)
            return path
        except OSError:
            pass
    raise RuntimeError("KModel not found: " + KMODEL_NAME)


def create_hotspot(ssid, password):
    print(
        "[AP] Cold-boot wait:",
        WIFI_COLD_BOOT_DELAY_SECONDS,
        "seconds",
    )
    for _ in range(WIFI_COLD_BOOT_DELAY_SECONDS):
        time.sleep(1)
        os.exitpoint()

    if len(password) < 8:
        raise ValueError("AP password must contain at least 8 characters")

    ap = network.WLAN(network.AP_IF)
    if not ap.active():
        ap.active(True)

    ap.config(ssid=ssid, key=password)

    start = time.ticks_ms()
    while True:
        ip_info = ap.ifconfig()
        if ap.active() and ip_info[0] != "0.0.0.0":
            print("[AP] Hotspot started")
            print("[AP] SSID:", ssid)
            print("[AP] Password:", password)
            print("[AP] IP:", ip_info[0])
            print("[AP] Subnet mask:", ip_info[1])
            return ap

        if (
            time.ticks_diff(time.ticks_ms(), start)
            >= AP_START_TIMEOUT_SECONDS * 1000
        ):
            raise RuntimeError("AP startup timed out")

        time.sleep_ms(500)
        os.exitpoint()


class BallRtspServer:
    def __init__(self):
        self.server = mm.rtsp_server()
        self.encoder_channel = VENC_CHN_ID_0
        self.running = False
        self.thread_finished = False
        self.sensor = None
        self.encoder = None
        self.detector = None
        self.link = None
        # Do not draw directly into the RTSP YUV420SP encoder frame. On this
        # firmware the default YUV rectangle appears green and may leave
        # compression trails. LCD RGB boxes and all detection logic stay on.
        self.overlay_enabled = False
        self.lcd_enabled = False
        self.lcd_initialized = False
        self.uart = None
        self.uart_enabled = False
        self.last_uart_send_ms = 0
        self.touch = None
        self.touch_enabled = False
        self.last_touch_poll_ms = 0
        self.last_touch_ms = 0
        self.origin_x = DEFAULT_ORIGIN_X

    def start(self):
        width = ALIGN_UP(VIDEO_WIDTH, 16)

        try:
            self.uart = YbUart(baudrate=UART_BAUDRATE)
            self.uart_enabled = True
            self.last_uart_send_ms = time.ticks_ms()
            self.uart.send("K230_UART_READY\r\n")
            print("[UART] Ready: GPIO9 TX, GPIO10 RX, 9600 8N1")
            print("[UART] Packet: [E,X,<center_x-origin_x>]")
        except Exception as error:
            self.uart = None
            self.uart_enabled = False
            print("[UART] Disabled; video functions remain active:", repr(error))

        try:
            self.touch = TOUCH(0)
            self.touch_enabled = True
            print("[TOUCH] Ready; touch the LCD to set X origin")
            print("[TOUCH] Default X origin:", self.origin_x)
        except Exception as error:
            self.touch = None
            self.touch_enabled = False
            print("[TOUCH] Disabled; other functions remain active:", repr(error))

        print("[START 1/8] Configure camera channels")
        self.sensor = Sensor()
        self.sensor.reset()

        # Channel 0 supplies YUV frames for drawing and RTSP encoding.
        self.sensor.set_framesize(
            width=width,
            height=VIDEO_HEIGHT,
            alignment=12,
            chn=CAM_CHN_ID_0,
        )
        self.sensor.set_pixformat(
            Sensor.YUV420SP,
            chn=CAM_CHN_ID_0,
        )

        # Channel 1 is captured once per loop and shared by YOLO and LCD.
        self.sensor.set_framesize(
            width=RGB888P_SIZE[0],
            height=RGB888P_SIZE[1],
            chn=AI_CHANNEL,
        )
        self.sensor.set_pixformat(
            PIXEL_FORMAT_RGB_888_PLANAR,
            chn=AI_CHANNEL,
        )

        if ENABLE_LCD:
            try:
                print("[LCD] Initialize ST7701 display only")
                Display.init(
                    Display.ST7701,
                    width=LCD_WIDTH,
                    height=LCD_HEIGHT,
                    to_ide=True,
                )
                self.lcd_initialized = True
                self.lcd_enabled = True
                print("[LCD] Ready; RGB camera frame will be shown")
            except Exception as error:
                print("[LCD] Disabled; RTSP remains active:", repr(error))

        print("[START 2/8] Configure H.264 buffers")
        self.encoder = Encoder()
        self.encoder.SetOutBufs(
            self.encoder_channel,
            8,
            width,
            VIDEO_HEIGHT,
        )

        self.link = None
        print("[START 3/8] Initialize MediaManager")
        MediaManager.init()
        print("[START 4/8] MediaManager ready")

        attributes = ChnAttrStr(
            self.encoder.PAYLOAD_TYPE_H264,
            self.encoder.H264_PROFILE_MAIN,
            width,
            VIDEO_HEIGHT,
            bit_rate=VIDEO_BIT_RATE,
            dst_frame_rate=VIDEO_FPS,
            src_frame_rate=VIDEO_FPS,
        )
        print("[START 5/8] Create H.264 encoder")
        self.encoder.Create(self.encoder_channel, attributes)

        print("[START 6/8] Start RTSP server")
        self.server.rtspserver_init(RTSP_PORT)
        self.server.rtspserver_createsession(
            RTSP_SESSION,
            mm.multi_media_type.media_h264,
            False,
        )
        self.server.rtspserver_start()
        print("[RTSP] Address:", self.url())

        print("[START 7/8] Start encoder and camera")
        self.encoder.Start(self.encoder_channel)
        self.sensor.run()

        self.running = True
        _thread.start_new_thread(self._stream_loop, ())
        print("[START 8/8] Unified YOLO + RTSP loop")

    def url(self):
        return self.server.rtspserver_getrtspurl(RTSP_SESSION)

    def _update_touch_origin(self, now):
        """Read one touch point and accept only a debounced down event."""
        if not self.touch_enabled:
            return
        if (
            time.ticks_diff(now, self.last_touch_poll_ms)
            < TOUCH_POLL_INTERVAL_MS
        ):
            return
        self.last_touch_poll_ms = now
        if time.ticks_diff(now, self.last_touch_ms) < TOUCH_DEBOUNCE_MS:
            return

        try:
            points = self.touch.read(1)
            if not points:
                return

            point = points[0]
            if point.event != TOUCH.EVENT_DOWN and point.event != 0:
                return

            touch_x = int(point.x)
            if touch_x < 0:
                touch_x = 0
            elif touch_x >= VIDEO_WIDTH:
                touch_x = VIDEO_WIDTH - 1

            self.origin_x = touch_x
            self.last_touch_ms = now
            print(
                "[TOUCH] New X origin:",
                self.origin_x,
                "LCD point:",
                int(point.x),
                int(point.y),
            )
        except Exception as error:
            self.touch_enabled = False
            print("[TOUCH] Disabled after read error:", repr(error))

    def _stream_loop(self):
        stream_data = StreamData()
        frame_info = k_video_frame_info()
        snapshot_count = 0
        encoded_packet_count = 0
        byte_count = 0
        gc_count = 0
        snapshot_failures = 0
        stats_start = time.ticks_ms()
        inference_count = 0
        consecutive_ai_failures = 0
        debug_result_printed = False
        model_load_attempted = False
        stream_started_ms = time.ticks_ms()
        last_raw_x = None
        filtered_x = None
        previous_velocity_x = None
        previous_velocity_ms = None
        velocity_x = 0.0
        predicted_x = None
        raw_history = []
        lost_frames = TRACK_RESET_FRAMES

        try:
            # Match Yahboom's official RTSP+AI architecture: camera channel 1
            # inference and channel 0 encoding are performed sequentially by
            # this one loop, so the two channels never compete in threads.
            print("[YOLO] Plain video first; model loads after stabilization")

            while self.running:
                now = time.ticks_ms()
                self._update_touch_origin(now)
                current_boxes = []
                ball_center_x = None
                x_diff = 0

                if (
                    not model_load_attempted
                    and time.ticks_diff(now, stream_started_ms)
                    >= INFERENCE_START_DELAY_MS
                ):
                    model_load_attempted = True
                    print("[YOLO] Loading model")
                    try:
                        self.detector = YOLO11(
                            task_type="detect",
                            mode="video",
                            kmodel_path=find_kmodel(),
                            labels=LABELS,
                            rgb888p_size=RGB888P_SIZE,
                            model_input_size=MODEL_INPUT_SIZE,
                            display_size=[VIDEO_WIDTH, VIDEO_HEIGHT],
                            conf_thresh=CONFIDENCE_THRESHOLD,
                            nms_thresh=NMS_THRESHOLD,
                            max_boxes_num=MAX_DRAW_BOXES,
                            debug_mode=0,
                        )
                        self.detector.config_preprocess()
                        print("[YOLO] Model ready; board-side boxes enabled")
                    except Exception as error:
                        self.detector = None
                        print(
                            "[YOLO] Disabled; RTSP remains active:",
                            repr(error),
                        )

                if self.detector is not None:
                    rgb_image = None
                    rgb_array = None
                    lcd_image = None
                    lcd_array = None
                    result = None
                    inference_start = now

                    try:
                        rgb_image = self.sensor.snapshot(chn=AI_CHANNEL)
                        if rgb_image == -1:
                            raise RuntimeError("RGB snapshot failed")

                        rgb_array = rgb_image.to_numpy_ref()
                        result = self.detector.run(rgb_array)
                        if not debug_result_printed:
                            print_result_summary(result)
                            debug_result_printed = True

                        candidates = extract_boxes(result)
                        selected = select_tracked_box(candidates, last_raw_x)
                        current_boxes = [selected] if selected is not None else []
                        consecutive_ai_failures = 0
                        if selected is not None:
                            best = selected
                            center_x = (best[0] + best[2]) // 2
                            center_y = (best[1] + best[3]) // 2
                            raw_history.append(center_x)
                            if len(raw_history) > 3:
                                raw_history.pop(0)
                            median_x = sorted(raw_history)[len(raw_history) // 2]
                            if filtered_x is None:
                                filtered_x = float(median_x)
                            else:
                                filtered_x += FILTER_ALPHA * (median_x - filtered_x)
                            last_raw_x = int(filtered_x)

                            if (
                                previous_velocity_x is None
                                or previous_velocity_ms is None
                            ):
                                velocity_x = 0.0
                            else:
                                velocity_dt_ms = time.ticks_diff(
                                    now,
                                    previous_velocity_ms,
                                )
                                if velocity_dt_ms > 0:
                                    raw_velocity_x = (
                                        (center_x - previous_velocity_x)
                                        * 1000.0
                                        / velocity_dt_ms
                                    )
                                    if raw_velocity_x > MAX_VELOCITY_PX_PER_S:
                                        raw_velocity_x = MAX_VELOCITY_PX_PER_S
                                    elif raw_velocity_x < -MAX_VELOCITY_PX_PER_S:
                                        raw_velocity_x = -MAX_VELOCITY_PX_PER_S

                                    if (
                                        abs(raw_velocity_x)
                                        < VELOCITY_DEADBAND_PX_PER_S
                                    ):
                                        raw_velocity_x = 0.0

                                    is_real_reversal = (
                                        velocity_x * raw_velocity_x < 0.0
                                        and abs(raw_velocity_x)
                                        >= VELOCITY_REVERSE_THRESHOLD_PX_PER_S
                                    )
                                    if is_real_reversal:
                                        velocity_x += VELOCITY_REVERSE_ALPHA * (
                                            raw_velocity_x - velocity_x
                                        )
                                    elif raw_velocity_x == 0.0:
                                        velocity_x += VELOCITY_BRAKE_ALPHA * (
                                            -velocity_x
                                        )
                                    else:
                                        velocity_x += VELOCITY_FILTER_ALPHA * (
                                            raw_velocity_x - velocity_x
                                        )

                            previous_velocity_x = center_x
                            previous_velocity_ms = now

                            prediction_offset_x = 0.0
                            if ENABLE_POSITION_PREDICTION:
                                prediction_time_ms = PREDICTION_TIME_MS
                                if (
                                    abs(velocity_x)
                                    >= PREDICTION_FAST_SPEED_PX_PER_S
                                ):
                                    prediction_time_ms += (
                                        PREDICTION_FAST_EXTRA_MS
                                    )
                                prediction_offset_x = (
                                    velocity_x * prediction_time_ms / 1000.0
                                )
                                if (
                                    prediction_offset_x
                                    > MAX_PREDICTION_OFFSET_PX
                                ):
                                    prediction_offset_x = (
                                        MAX_PREDICTION_OFFSET_PX
                                    )
                                elif (
                                    prediction_offset_x
                                    < -MAX_PREDICTION_OFFSET_PX
                                ):
                                    prediction_offset_x = (
                                        -MAX_PREDICTION_OFFSET_PX
                                    )

                            predicted_x = int(
                                round(filtered_x + prediction_offset_x)
                            )
                            if predicted_x < 0:
                                predicted_x = 0
                            elif predicted_x >= VIDEO_WIDTH:
                                predicted_x = VIDEO_WIDTH - 1

                            lost_frames = 0
                            ball_center_x = predicted_x
                            x_diff = predicted_x - self.origin_x
                            print(
                                "BALL:",
                                last_raw_x,
                                center_y,
                                "pred=",
                                predicted_x,
                                "vx=",
                                int(velocity_x),
                                "position=",
                                horizontal_position(predicted_x),
                                "pdx=",
                                x_diff,
                                "score=",
                                best[4],
                            )
                        else:
                            lost_frames += 1
                            if lost_frames >= TRACK_RESET_FRAMES:
                                last_raw_x = None
                                filtered_x = None
                                previous_velocity_x = None
                                previous_velocity_ms = None
                                velocity_x = 0.0
                                predicted_x = None
                                raw_history = []
                            print("BALL: NONE")

                        uart_now = time.ticks_ms()
                        if (
                            self.uart_enabled
                            and time.ticks_diff(
                                uart_now,
                                self.last_uart_send_ms,
                            ) >= UART_SEND_INTERVAL_MS
                        ):
                            try:
                                self.uart.send(
                                    make_uart_packet(
                                        ball_center_x,
                                        self.origin_x,
                                    )
                                )
                                # Start the next 50 ms period only after this
                                # packet has actually been handed to the UART.
                                self.last_uart_send_ms = time.ticks_ms()
                            except Exception as error:
                                self.uart_enabled = False
                                print(
                                    "[UART] Disabled after send error; video functions remain active:",
                                    repr(error),
                                )

                        # Keep the proven LCD path: convert the AI RGB planar
                        # frame to HWC and show it on the LCD.  This is separate
                        # from RTSP's YUV encoder buffer, so it cannot corrupt
                        # the network stream.
                        if self.lcd_enabled:
                            try:
                                lcd_image, lcd_array = planar_rgb_to_lcd_image(
                                    rgb_array
                                )
                                draw_roi_on_rgb(lcd_image)
                                draw_touch_origin_on_rgb(
                                    lcd_image,
                                    self.origin_x,
                                )
                                if current_boxes:
                                    draw_tracking_on_rgb(
                                        lcd_image,
                                        current_boxes[0],
                                        filtered_x,
                                        predicted_x,
                                        x_diff,
                                    )
                                Display.show_image(
                                    lcd_image,
                                    0,
                                    LCD_IMAGE_Y,
                                )
                            except Exception as error:
                                self.lcd_enabled = False
                                print("[LCD] Display failed:", repr(error))

                        inference_count += 1
                        if inference_count % 10 == 0:
                            print(
                                "[YOLO] inference ms:",
                                time.ticks_diff(time.ticks_ms(), inference_start),
                                "boxes:",
                                len(current_boxes),
                            )
                    except Exception as error:
                        current_boxes = []
                        consecutive_ai_failures += 1
                        print(
                            "[YOLO] inference retry:",
                            consecutive_ai_failures,
                            repr(error),
                        )
                        if consecutive_ai_failures >= MAX_CONSECUTIVE_AI_FAILURES:
                            print(
                                "[YOLO] Disabled after repeated failures; RTSP remains active"
                            )
                            self.detector.deinit()
                            self.detector = None
                    finally:
                        result = None
                        rgb_array = None
                        lcd_image = None
                        lcd_array = None
                        rgb_image = None

                    if (
                        inference_count > 0
                        and inference_count % INFERENCE_GC_INTERVAL == 0
                    ):
                        gc.collect()

                else:
                    # Show the camera even before YOLO loads or if model
                    # initialization fails.  LCD must not depend on AI state.
                    rgb_image = None
                    rgb_array = None
                    lcd_image = None
                    lcd_array = None
                    try:
                        rgb_image = self.sensor.snapshot(chn=AI_CHANNEL)
                        if rgb_image == -1:
                            raise RuntimeError("RGB snapshot failed")
                        rgb_array = rgb_image.to_numpy_ref()
                        if self.lcd_enabled:
                            lcd_image, lcd_array = planar_rgb_to_lcd_image(
                                rgb_array
                            )
                            draw_roi_on_rgb(lcd_image)
                            draw_touch_origin_on_rgb(
                                lcd_image,
                                self.origin_x,
                            )
                            Display.show_image(
                                lcd_image,
                                0,
                                LCD_IMAGE_Y,
                            )
                    except Exception as error:
                        if self.lcd_enabled:
                            self.lcd_enabled = False
                            print("[LCD] Standalone display failed:", repr(error))
                    finally:
                        rgb_image = None
                        rgb_array = None
                        lcd_image = None
                        lcd_array = None

                # Take the YUV frame only after AI has released its RGB frame,
                # draw on it, then send this exact frame to H.264 immediately.
                try:
                    yuv_image = self.sensor.snapshot(chn=CAM_CHN_ID_0)
                except Exception as error:
                    snapshot_failures += 1
                    if snapshot_failures == 1 or snapshot_failures % 10 == 0:
                        print(
                            "[RTSP] channel 0 snapshot retry:",
                            snapshot_failures,
                            repr(error),
                        )
                    time.sleep_ms(20)
                    continue

                if yuv_image == -1:
                    snapshot_failures += 1
                    time.sleep_ms(20)
                    continue

                snapshot_failures = 0

                if self.overlay_enabled and current_boxes:
                    try:
                        draw_boxes_on_yuv(yuv_image, current_boxes)
                    except Exception as error:
                        self.overlay_enabled = False
                        print(
                            "[YOLO] Board-side overlay disabled; RTSP remains active:",
                            repr(error),
                        )

                frame_info.v_frame.width = yuv_image.width()
                frame_info.v_frame.height = yuv_image.height()
                frame_info.v_frame.pixel_format = Sensor.YUV420SP
                frame_info.pool_id = yuv_image.poolid()
                frame_info.v_frame.phys_addr[0] = yuv_image.phyaddr()

                uv_offset = yuv_image.width() * yuv_image.height() + 3072
                frame_info.v_frame.phys_addr[1] = (
                    frame_info.v_frame.phys_addr[0] + uv_offset
                )

                self.encoder.SendFrame(self.encoder_channel, frame_info)
                self.encoder.GetStream(self.encoder_channel, stream_data)

                for index in range(stream_data.pack_cnt):
                    packet_size = stream_data.data_size[index]
                    encoded_packet_count += 1
                    byte_count += packet_size
                    payload = bytes(
                        uctypes.bytearray_at(
                            stream_data.data[index],
                            packet_size,
                        )
                    )
                    self.server.rtspserver_sendvideodata(
                        RTSP_SESSION,
                        payload,
                        packet_size,
                        1000,
                    )

                self.encoder.ReleaseStream(
                    self.encoder_channel,
                    stream_data,
                )

                yuv_image = None
                snapshot_count += 1
                gc_count += 1

                if gc_count >= 100:
                    gc.collect()
                    gc_count = 0

                now = time.ticks_ms()
                elapsed_ms = time.ticks_diff(now, stats_start)
                if elapsed_ms >= 5000:
                    print(
                        "[RTSP] snapshots/5s:",
                        snapshot_count,
                        "packets/5s:",
                        encoded_packet_count,
                        "bytes/5s:",
                        byte_count,
                    )
                    snapshot_count = 0
                    encoded_packet_count = 0
                    byte_count = 0
                    stats_start = now

                time.sleep_us(10)
                os.exitpoint()

        except BaseException as error:
            print("Ball RTSP stream error:", repr(error))
        finally:
            self.thread_finished = True

    def stop(self):
        if not self.running:
            return

        self.running = False
        while not self.thread_finished:
            time.sleep_ms(50)

        if self.sensor is not None:
            self.sensor.stop()

        if self.encoder is not None:
            self.encoder.Stop(self.encoder_channel)
            self.encoder.Destroy(self.encoder_channel)

        if self.detector is not None:
            self.detector.deinit()

        if self.uart is not None:
            try:
                self.uart.deinit()
            except Exception:
                pass
            self.uart = None
            self.uart_enabled = False

        self.touch = None
        self.touch_enabled = False

        if self.lcd_initialized:
            Display.deinit()
            self.lcd_initialized = False

        self.server.rtspserver_stop()
        self.server.rtspserver_deinit()
        MediaManager.deinit()
        gc.collect()


ap = None
rtsp = None

try:
    ap = create_hotspot(AP_SSID, AP_PASSWORD)
    rtsp = BallRtspServer()
    rtsp.start()

    print("Ball YOLO11 RTSP started")
    print("Connect the phone to hotspot:", AP_SSID)
    print("Open this address:")
    print(rtsp.url())

    while True:
        time.sleep(1)
        os.exitpoint()

except KeyboardInterrupt:
    print("Ball RTSP stopped by user")
except Exception as error:
    print("Ball RTSP error:", repr(error))
finally:
    if rtsp is not None:
        rtsp.stop()
    if ap is not None:
        try:
            ap.active(False)
        except Exception:
            pass
    gc.collect()
