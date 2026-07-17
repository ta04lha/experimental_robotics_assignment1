import cv2
import os

def main():
    # Force the path to resolve inside your workspace structure
    package_base = os.path.expanduser("~/ros2_ws/src/aruco_visual_servoing/aruco_visual_servoing")
    texture_path = os.path.join(package_base, "models", "textures")
    os.makedirs(texture_path, exist_ok=True)

    # Define dictionary matching modern standards
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)

    for i in range(5):
        # Version-proof asset extraction framework
        try:
            # Try OpenCV 4.7.0+ function name
            img = cv2.aruco.generateImageMarker(dictionary, i, 200)
        except AttributeError:
            # Fallback to OpenCV 4.5.x / 4.6.x function name
            img = cv2.aruco.drawMarker(dictionary, i, 200)
        
        filename = os.path.join(texture_path, f"marker_{i}.png")
        cv2.imwrite(filename, img)
        print(f"Generated modern image token at: {filename}")

if __name__ == '__main__':
    main()
