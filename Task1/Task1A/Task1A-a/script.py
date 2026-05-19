#!/usr/bin/env python3
import cv2
import numpy as np 


def analyze_arena(input_image):

    # ==========================================
    # LOAD IMAGE
    # ==========================================

    image = cv2.imread(input_image)

    if image is None:

        print("Error loading image.")
        return {}

    # ==========================================
    # INITIALIZE OUTPUT
    # ==========================================

    result = {

        "arena_size": None,
        "start": None,
        "goal": None,
        "special_cells": {}

    }

    # ==========================================
    # WRITE YOUR LOGIC BELOW
    height, width = image.shape[:2]

    # The supplied arena images are generated with a 40 px margin and 80 px cells.
    # This is more reliable than searching for the biggest white contour, because
    # individual white checkerboard cells are separate contours.
    margin = 40
    cell_size = 80
    grid_size = int(round((min(height, width) - 2 * margin) / cell_size))

    if grid_size not in (8, 10, 12):
        # Fallback for resized images: find the large square board boundary.
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        board_mask = cv2.inRange(gray, 35, 255)
        contours, _ = cv2.findContours(board_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        if contours:
            biggest = max(contours, key=cv2.contourArea)
            x, y, w, h = cv2.boundingRect(biggest)
            margin_x = x
            margin_y = y
            board_size = min(w, h)
            grid_size = min((8, 10, 12), key=lambda s: abs(board_size / s - 80))
            cell_w = board_size / grid_size
            cell_h = board_size / grid_size
        else:
            return result
    else:
        margin_x = margin
        margin_y = margin
        cell_w = cell_size
        cell_h = cell_size

    result["arena_size"] = grid_size

    def coord(col, row):
        return chr(ord("A") + col) + str(grid_size - row)

    def count_mask_pixels(cell, color_name):
        b, g, r = cv2.split(cell)

        if color_name == "RED":
            mask = (r > 150) & (g < 90) & (b < 90)
        elif color_name == "GREEN":
            mask = (g > 150) & (r < 90) & (b < 90)
        elif color_name == "BLUE":
            mask = (b > 150) & (g < 90) & (r < 90)
        elif color_name == "ORANGE":
            mask = (r > 150) & (g > 80) & (g < 210) & (b < 90)
        elif color_name == "YELLOW":
            mask = (r > 150) & (g > 220) & (b < 90)
        elif color_name == "CYAN":
            mask = (b > 150) & (g > 150) & (r < 90)
        else:
            return 0

        return int(np.count_nonzero(mask))

    for row in range(grid_size):
        for col in range(grid_size):
            x1 = int(round(margin_x + col * cell_w))
            y1 = int(round(margin_y + row * cell_h))
            x2 = int(round(margin_x + (col + 1) * cell_w))
            y2 = int(round(margin_y + (row + 1) * cell_h))

            cell_w_px = x2 - x1
            cell_h_px = y2 - y1
            pad_x = max(2, int(cell_w_px * 0.08))
            pad_y = max(2, int(cell_h_px * 0.08))

            cell = image[y1 + pad_y:y2 - pad_y, x1 + pad_x:x2 - pad_x]
            if cell.size == 0:
                continue

            cell_area = cell.shape[0] * cell.shape[1]
            position = coord(col, row)

            counts = {
                "DANGER": count_mask_pixels(cell, "RED"),
                "SAFE": count_mask_pixels(cell, "GREEN"),
                "REFUEL": count_mask_pixels(cell, "BLUE"),
                "SLOW": count_mask_pixels(cell, "ORANGE"),
                "START": count_mask_pixels(cell, "YELLOW"),
                "GOAL": count_mask_pixels(cell, "CYAN"),
            }

            special_name, special_count = max(
                ((name, counts[name]) for name in ("DANGER", "SAFE", "REFUEL", "SLOW")),
                key=lambda item: item[1]
            )

            # Full colored special cells occupy most of the square.
            if special_count > cell_area * 0.35:
                result["special_cells"][position] = special_name

            # Start and goal are letters, so they occupy far fewer pixels.
            if counts["START"] > max(40, cell_area * 0.03):
                result["start"] = position

            if counts["GOAL"] > max(40, cell_area * 0.03):
                result["goal"] = position

     
   
    
    #===================================

    '''
    Steps you may follow:

    1. Detect arena size
    2. Divide arena into grid cells
    3. Convert image to HSV 
    4. Detect START cell
    5. Detect GOAL cell
    6. Detect special colored cells
    7. Map cells to arena coordinates
    8. Store outputs in result dictionary

    Color Meaning
    Red : Danger Zone
    Green : Safe Zone
    Blue : Refuel Station
    Orange : Slow Terrain
    Yellow : Start Position
    Cyan : Goal Position
    '''
    # Example:

    # result["arena_size"] = 8
    # result["start"] = "A1"
    # result["goal"] = "H8"

    # result["special_cells"]["B2"] = "DANGER"
    # result["special_cells"]["D5"] = "SAFE"

    # ==========================================
    # SORT SPECIAL CELLS
    # ==========================================

    sorted_cells = dict(

        sorted(

            result["special_cells"].items(),

            key=lambda item: (

                item[0][0],
                int(item[0][1:])

            )
        )
    )

    result["special_cells"] = sorted_cells

    # ==========================================
    # RETURN FINAL OUTPUT
    # ==========================================

    return result