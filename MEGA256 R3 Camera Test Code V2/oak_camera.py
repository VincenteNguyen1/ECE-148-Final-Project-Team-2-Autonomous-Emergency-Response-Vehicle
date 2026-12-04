
import cv2
import depthai as dai

# Create pipeline
with dai.Pipeline() as pipeline:

    # Create RGB camera
    cam = pipeline.create(dai.node.Camera).build()

    # Request a 640x480 camera output
    cameraOutput = cam.requestOutput(
        (640, 480),
        type=dai.ImgFrame.Type.BGR888p
    )

    # Create output queue
    qRgb = cameraOutput.createOutputQueue()

    print("Connecting to OAK-D Lite...")
    
    # Start camera
    pipeline.start()

    print("Camera started! Press Q to exit.")

    # Display camera feed
    while pipeline.isRunning():

        frame = qRgb.get().getCvFrame()

        cv2.imshow("OAK-D Lite Camera", frame)

        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

cv2.destroyAllWindows()
