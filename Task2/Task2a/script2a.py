import cv2
import numpy as np
import glob

def localize_bot():
    """
    Task 2A: Camera Calibration and ArUco Pose Estimation
    """
    # Initialize the output dictionary with exact keys required by the evaluator
    result = {
        "camera_matrix_trace": 0.0,
        "markers": {}
    }
    # ==========================================
    # STEP 1: Camera Calibration
    # ==========================================
    # TODO: Define the real-world 3D coordinates for the checkerboard corners (9x6 grid, 2.5cm square size)
    checkerboard_size = (9, 6)
    square_size = 2.5

    objp = np.zeros((checkerboard_size[0] * checkerboard_size[1], 3), np.float32)
    objp[:, :2] = np.mgrid[0:checkerboard_size[0], 0:checkerboard_size[1]].T.reshape(-1, 2)
    objp *= square_size
    
    # TODO: Use glob to read all images from the 'calibration_images' folder
    images = sorted(glob.glob("calibration_images/*.png"))
    
    # TODO: Loop through the images, convert to grayscale, and use cv2.findChessboardCorners()
    objpoints = []
    imgpoints = []
    gray = None

    criteria = (
        cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER,
        30,
        0.001
    )

    for image_path in images:
        img = cv2.imread(image_path)
        if img is None:
            continue

        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        ret, corners = cv2.findChessboardCorners(gray, checkerboard_size, None)

        if ret:
            refined_corners = cv2.cornerSubPix(
                gray,
                corners,
                (11, 11),
                (-1, -1),
                criteria
            )

            objpoints.append(objp)
            imgpoints.append(refined_corners)
    
    # TODO: Use cv2.calibrateCamera() to calculate the camera matrix (mtx) and distortion coefficients (dist)
    if not objpoints or gray is None:
        return result

    _, mtx, dist, _, _ = cv2.calibrateCamera(
        objpoints,
        imgpoints,
        gray.shape[::-1],
        None,
        None
    )
    
    # TODO: Calculate the trace of the camera matrix (sum of the main diagonal elements)
    # result["camera_matrix_trace"] = round(trace_value, 2)
    trace_value = float(np.trace(mtx))
    result["camera_matrix_trace"] = round(trace_value, 2)


    # ==========================================
    # STEP 2: Image Undistortion
    # ==========================================
    # TODO: Read the target image 'test_images/test_arena.png'
    target_img = cv2.imread("test_images/test_arena.jpg")

    if target_img is None:
        return result
    
    # TODO: Use cv2.undistort() with your calculated mtx and dist to fix the image
    undistorted = cv2.undistort(target_img, mtx, dist, None, mtx)


    # ==========================================
    # STEP 3: ArUco Detection & Pose Estimation
    # ==========================================
    # TODO: Initialize the ArUco detector for DICT_4X4_50
    if hasattr(cv2.aruco, "getPredefinedDictionary"):
        aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    else:
        aruco_dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)

    if hasattr(cv2.aruco, "DetectorParameters"):
        parameters = cv2.aruco.DetectorParameters()
    else:
        parameters = cv2.aruco.DetectorParameters_create()
    
    # TODO: Detect markers in the UNDISTORTED image
    gray_undistorted = cv2.cvtColor(undistorted, cv2.COLOR_BGR2GRAY)

    if hasattr(cv2.aruco, "ArucoDetector"):
        detector = cv2.aruco.ArucoDetector(aruco_dict, parameters)
        corners, ids, _ = detector.detectMarkers(gray_undistorted)
    else:
        corners, ids, _ = cv2.aruco.detectMarkers(
            gray_undistorted,
            aruco_dict,
            parameters=parameters
        )
    
    # TODO: For each detected marker, use cv2.solvePnP() to estimate its pose
    # Hint: You need the real-world 3D coordinates of the marker corners (Marker size is 5.0 cm)
    marker_size = 5.0
    half_marker = marker_size / 2.0

    marker_points = np.array([
        [-half_marker,  half_marker, 0.0],
        [ half_marker,  half_marker, 0.0],
        [ half_marker, -half_marker, 0.0],
        [-half_marker, -half_marker, 0.0]
    ], dtype=np.float32)
    
    # TODO: Extract the z-distance and x-offset from the translation vector (tvec)
    # Populate the result dictionary in the format: result["markers"]["id_<num>"] = {"distance_z": <val>, "x_offset": <val>}
    if ids is not None:
        for marker_corners, marker_id in zip(corners, ids.flatten()):
            image_points = marker_corners.reshape(4, 2).astype(np.float32)

            success, _, tvec = cv2.solvePnP(
                marker_points,
                image_points,
                mtx,
                np.zeros_like(dist),
                flags=cv2.SOLVEPNP_IPPE_SQUARE
            )

            if success:
                result["markers"][f"id_{int(marker_id)}"] = {
                    "distance_z": round(float(tvec[2][0]), 1),
                    "x_offset": round(float(tvec[0][0]), 1)
                }

    # ==========================================
    # SORT MARKERS BY ARUCO ID
    # ==========================================
    result["markers"] = dict(

        sorted(

            result["markers"].items(),

            key=lambda item: int(
                item[0].split("_")[1]
            ),
            reverse=True
        )

    )

    # ==========================================
    # RETURN FINAL OUTPUT
    # ==========================================

    return result

if __name__ == "__main__":
    # Test your function
    output = localize_bot()
    print("Task 2A Output:")
    print(output)