import cv2
import numpy as np

def map_arena():
    """
    Task 2B: Perspective Transformation and Coordinate Mapping
    """
    # Initialize the output dictionary
    result = {
        "corner_points_detected": [],
        "robot_pixel_coord": [],
        "robot_real_world_coord": []
    }

    # ==========================================
    # STEP 1: Corner Detection (Color Tracking)
    # ==========================================
    # TODO: Read the target image 'test_images/angled_arena.png'
    image = cv2.imread("test_images/angled_arena.png")

    if image is None:
        return result
    
    # TODO: Convert the image to HSV color space
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    
    # TODO: Create HSV masks to isolate the Red, Green, Blue, and Yellow corners
    red_mask_1 = cv2.inRange(hsv, np.array([0, 80, 80]), np.array([10, 255, 255]))
    red_mask_2 = cv2.inRange(hsv, np.array([170, 80, 80]), np.array([180, 255, 255]))
    red_mask = cv2.bitwise_or(red_mask_1, red_mask_2)

    green_mask = cv2.inRange(hsv, np.array([40, 80, 80]), np.array([85, 255, 255]))
    blue_mask = cv2.inRange(hsv, np.array([100, 80, 80]), np.array([130, 255, 255]))
    yellow_mask = cv2.inRange(hsv, np.array([20, 80, 80]), np.array([35, 255, 255]))
    
    # TODO: Find contours for each mask and calculate the centroid (cx, cy) using moments (M["m10"] / M["m00"])
    def find_centroid(mask):
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None

        contour = max(contours, key=cv2.contourArea)
        M = cv2.moments(contour)

        if M["m00"] == 0:
            return None

        cx = int(M["m10"] / M["m00"])
        cy = int(M["m01"] / M["m00"])
        return [cx, cy]

    red_point = find_centroid(red_mask)
    green_point = find_centroid(green_mask)
    blue_point = find_centroid(blue_mask)
    yellow_point = find_centroid(yellow_mask)
    
    if red_point is None or green_point is None or blue_point is None or yellow_point is None:
        return result
    
    # TODO: Store the coordinates in the exact order: [Top-Left(Red), Top-Right(Green), Bottom-Right(Blue), Bottom-Left(Yellow)]
    # result["corner_points_detected"] = [[cx_r, cy_r], [cx_g, cy_g], [cx_b, cy_b], [cx_y, cy_y]]
    result["corner_points_detected"] = [red_point, green_point, blue_point, yellow_point]


    # ==========================================
    # STEP 2: Perspective Transformation
    # ==========================================
    # TODO: Define your source points as a float32 numpy array (the 4 centroids calculated above)
    src_points = np.float32(result["corner_points_detected"])
    
    # TODO: Define your destination points as a flat 500x500 pixel square
    # Example: [[0,0], [500,0], [500,500], [0,500]]
    dst_points = np.float32([
        [0, 0],
        [500, 0],
        [500, 500],
        [0, 500]
    ])
    
    # TODO: Use cv2.getPerspectiveTransform() to calculate the 3x3 Homography Matrix
    matrix = cv2.getPerspectiveTransform(src_points, dst_points)
    
    # TODO: Apply cv2.warpPerspective() to flatten the angled arena into a 500x500 top-down view
    warped = cv2.warpPerspective(image, matrix, (500, 500))
    cv2.imwrite("birdsview.png", warped)


    # ==========================================
    # STEP 3: Robot Detection on Warped Arena
    # ==========================================
    # TODO: On the NEW warped 500x500 image, initialize an ArUco detector (DICT_4X4_50)
    if hasattr(cv2.aruco, "getPredefinedDictionary"):
        aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    else:
        aruco_dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)

    if hasattr(cv2.aruco, "DetectorParameters"):
        parameters = cv2.aruco.DetectorParameters()
    else:
        parameters = cv2.aruco.DetectorParameters_create()
    
    # TODO: Detect the marker representing the robot (ID 1)
    gray_warped = cv2.cvtColor(warped, cv2.COLOR_BGR2GRAY)

    if hasattr(cv2.aruco, "ArucoDetector"):
        detector = cv2.aruco.ArucoDetector(aruco_dict, parameters)
        corners, ids, _ = detector.detectMarkers(gray_warped)
    else:
        corners, ids, _ = cv2.aruco.detectMarkers(
            gray_warped,
            aruco_dict,
            parameters=parameters
        )
    
    # TODO: Calculate the center pixel coordinates (cx, cy) of the detected marker
    # result["robot_pixel_coord"] = [cx, cy]
    if ids is not None:
        for marker_corners, marker_id in zip(corners, ids.flatten()):
            if int(marker_id) == 1:
                points = marker_corners.reshape(4, 2)
                cx = int(np.mean(points[:, 0]))
                cy = int(np.mean(points[:, 1]))
                result["robot_pixel_coord"] = [cx, cy]
                break


    # ==========================================
    # STEP 4: Real-World Coordinate Conversion
    # ==========================================
    # Context: The 500x500 pixel warped image represents a physical arena of 200cm x 200cm.
    # The top-left corner is the origin [0.0, 0.0] cm.
    
    # TODO: Use linear scaling to convert the robot's pixel coordinates to real-world centimeters.
    # result["robot_real_world_coord"] = [x_cm, y_cm]
    if result["robot_pixel_coord"]:
        x_pixel, y_pixel = result["robot_pixel_coord"]
        x_cm = x_pixel * 200.0 / 500.0
        y_cm = y_pixel * 200.0 / 500.0
        result["robot_real_world_coord"] = [round(x_cm, 1), round(y_cm, 1)]


    return result
    
     
if __name__ == "__main__":
    # Test your function
    output = map_arena()
    print("Task 2B Output:")
    print(output)