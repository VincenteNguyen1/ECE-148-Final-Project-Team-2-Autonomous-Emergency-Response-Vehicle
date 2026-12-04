import os
import time
import cv2
import depthai as dai
import mediapipe as mp
import serial


SERIAL_PORT = os.environ.get("MEGA_SERIAL_PORT", "/dev/ttyACM0")
BAUD_RATE = 115200
CONFIDENCE_THRESHOLD = 0.50

BOX1_OPEN = 150
BOX1_CLOSED = 60

BOX2_OPEN = 150
BOX2_CLOSED = 60

mega = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.5)
time.sleep(2.0)


def send_servo(servo_id: int, angle: int):
    command = f"{servo_id},{angle}\n".encode("ascii")
    mega.write(command)
    reply = mega.readline().decode("ascii", errors="replace").strip()
    expected = f"OK:S{servo_id}={angle}"
    if reply != expected:
        raise RuntimeError(f"Mega reply was {reply!r}; expected {expected!r}")
    print(f"Mega replied: {reply}")


def send_servo_pair(s1: int, s2: int):
    # The Mega accepts one servo ID and angle per newline-delimited command.
    send_servo(1, s1)
    send_servo(2, s2)


# --------------------------------
# MediaPipe Gesture Recognizer
# --------------------------------
BaseOptions = mp.tasks.BaseOptions
GestureRecognizer = mp.tasks.vision.GestureRecognizer
GestureRecognizerOptions = mp.tasks.vision.GestureRecognizerOptions
VisionRunningMode = mp.tasks.vision.RunningMode

options = GestureRecognizerOptions(
    base_options=BaseOptions(model_asset_path="models/gesture_recognizer.task"),
    running_mode=VisionRunningMode.VIDEO,
    num_hands=1,
)

active_box = "NONE"
current_s1 = BOX1_CLOSED
current_s2 = BOX2_CLOSED

try:
    with dai.Pipeline() as pipeline:
        cam = pipeline.create(dai.node.Camera).build()
        cameraOutput = cam.requestOutput((640, 480), type=dai.ImgFrame.Type.BGR888p)
        qRgb = cameraOutput.createOutputQueue()

        with GestureRecognizer.create_from_options(options) as recognizer:
            pipeline.start()
            print("OAK-D Lite connected! Press Q to exit.")

            while pipeline.isRunning():
                frame = qRgb.get().getCvFrame()
                rgb_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb_frame)

                timestamp_ms = int(time.monotonic() * 1000)
                result = recognizer.recognize_for_video(mp_image, timestamp_ms)

                if result.gestures:
                    gesture = result.gestures[0][0]
                    name = gesture.category_name
                    confidence = gesture.score

                    label = f"{name}: {confidence:.2f}"
                    cv2.putText(
                        frame, label, (20, 40),
                        cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2
                    )

                    if confidence >= CONFIDENCE_THRESHOLD:
                        if name == "Closed_Fist" and active_box != "BOX1":
                            current_s1, current_s2 = BOX1_OPEN, BOX2_CLOSED
                            active_box = "BOX1"
                            print(f"{label} -> Open BOX 1, close BOX 2 ({current_s1},{current_s2})")
                            send_servo_pair(current_s1, current_s2)

                        elif name == "Open_Palm" and active_box != "BOX2":
                            current_s1, current_s2 = BOX1_CLOSED, BOX2_OPEN
                            active_box = "BOX2"
                            print(f"{label} -> Open BOX 2, close BOX 1 ({current_s1},{current_s2})")
                            send_servo_pair(current_s1, current_s2)

                        elif name == "Thumb_Up" and active_box != "NONE":
                            current_s1, current_s2 = BOX1_CLOSED, BOX2_CLOSED
                            active_box = "NONE"
                            print(f"{label} -> Close BOTH boxes ({current_s1},{current_s2})")
                            send_servo_pair(current_s1, current_s2)
                else:
                    cv2.putText(
                        frame, "No gesture detected", (20, 40),
                        cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 0, 255), 2
                    )

                cv2.putText(
                    frame, f"Open Box: {active_box}", (20, 80),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.85, (255, 255, 0), 2
                )

                for hand in result.hand_landmarks:
                    for point in hand:
                        x = int(point.x * frame.shape[1])
                        y = int(point.y * frame.shape[0])
                        cv2.circle(frame, (x, y), 5, (255, 0, 0), -1)

                cv2.imshow("OAK-D Lite Gesture Recognition", frame)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
finally:
    cv2.destroyAllWindows()
    if mega.is_open:
        mega.close()
