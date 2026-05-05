"""
vision/preprocessing.py
Xử lý ảnh: chuyển đổi format, làm mờ, phát hiện cạnh, v.v.
"""

import numpy as np
import cv2
import config


def to_gray(img):
    """Chuyển ảnh OpenCV BGR sang grayscale."""
    return cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)


def gaussian_blur(gray, kernel_size=None):
    """Làm mờ Gaussian."""
    if kernel_size is None:
        kernel_size = config.BLUR_KERNEL_SIZE
    return cv2.GaussianBlur(gray, kernel_size, 0)


def canny_edges(blur, threshold1=None, threshold2=None):
    """Phát hiện cạnh bằng Canny."""
    if threshold1 is None:
        threshold1 = config.CANNY_THRESHOLD1
    if threshold2 is None:
        threshold2 = config.CANNY_THRESHOLD2
    return cv2.Canny(blur, threshold1, threshold2)


class ImagePreprocessor:
    """Xử lý sơ bộ ảnh"""

    def __init__(self, verbose=True):
        """
        Khởi tạo preprocessor
        
        Args:
            verbose: In log chi tiết hay không
        """
        self.verbose = verbose

    def rgb_to_gray(self, image):
        """
        Chuyển đổi ảnh RGB sang grayscale
        
        Args:
            image: numpy array RGB shape (H, W, 3)
            
        Returns:
            gray_image: numpy array grayscale shape (H, W)
        """
        try:
            gray = cv2.cvtColor(image, cv2.COLOR_RGB2GRAY)
            return gray
        except Exception as e:
            if self.verbose:
                print(f"✗ Lỗi trong rgb_to_gray: {e}")
            return None

    def to_gray(self, image):
        """Wrapper cho pipeline BGR OpenCV."""
        try:
            return to_gray(image)
        except Exception as e:
            if self.verbose:
                print(f"✗ Lỗi trong to_gray: {e}")
            return None

    def apply_gaussian_blur(self, image, kernel_size=None):
        """
        Áp dụng Gaussian blur để làm mờ ảnh
        
        Args:
            image: Input image (có thể RGB hoặc grayscale)
            kernel_size: Kernel size tuple (default từ config)
            
        Returns:
            blurred: Blurred image
        """
        if kernel_size is None:
            kernel_size = config.BLUR_KERNEL_SIZE

        try:
            blurred = gaussian_blur(image, kernel_size)
            return blurred
        except Exception as e:
            if self.verbose:
                print(f"✗ Lỗi trong apply_gaussian_blur: {e}")
            return None

    def apply_canny_edge_detection(self, image, threshold1=None, threshold2=None):
        """
        Áp dụng Canny edge detection
        
        Args:
            image: Input image (grayscale)
            threshold1: Lower threshold (default từ config)
            threshold2: Upper threshold (default từ config)
            
        Returns:
            edges: Binary image với các cạnh được detect
        """
        if threshold1 is None:
            threshold1 = config.CANNY_THRESHOLD1
        if threshold2 is None:
            threshold2 = config.CANNY_THRESHOLD2

        try:
            edges = canny_edges(image, threshold1, threshold2)
            return edges
        except Exception as e:
            if self.verbose:
                print(f"✗ Lỗi trong apply_canny_edge_detection: {e}")
            return None

    def apply_morphological_operations(self, image, operation='close', kernel_size=5):
        """
        Áp dụng morphological operations (dilate, erode, close, open)
        
        Args:
            image: Input binary image
            operation: 'dilate', 'erode', 'close', 'open'
            kernel_size: Kernel size
            
        Returns:
            result: Processed image
        """
        try:
            kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (kernel_size, kernel_size))

            if operation == 'dilate':
                result = cv2.dilate(image, kernel, iterations=1)
            elif operation == 'erode':
                result = cv2.erode(image, kernel, iterations=1)
            elif operation == 'close':
                result = cv2.morphologyEx(image, cv2.MORPH_CLOSE, kernel, iterations=1)
            elif operation == 'open':
                result = cv2.morphologyEx(image, cv2.MORPH_OPEN, kernel, iterations=1)
            else:
                result = image

            return result
        except Exception as e:
            if self.verbose:
                print(f"✗ Lỗi trong apply_morphological_operations: {e}")
            return None

    def apply_bilateral_filter(self, image, d=9, sigma_color=75, sigma_space=75):
        """
        Áp dụng bilateral filter để bảo toàn cạnh đồng thời làm mờ
        
        Args:
            image: Input image
            d: Diameter of pixel neighborhood
            sigma_color: Filter sigma in the color space
            sigma_space: Filter sigma in the coordinate space
            
        Returns:
            filtered: Filtered image
        """
        try:
            filtered = cv2.bilateralFilter(image, d, sigma_color, sigma_space)
            return filtered
        except Exception as e:
            if self.verbose:
                print(f"✗ Lỗi trong apply_bilateral_filter: {e}")
            return None

    def enhance_contrast(self, image, clip_limit=2.0, tile_size=8):
        """
        Tăng cường độ tương phản bằng CLAHE (Contrast Limited Adaptive Histogram Equalization)
        
        Args:
            image: Input grayscale image
            clip_limit: Threshold for contrast limiting
            tile_size: Size of grid for histogram equalization
            
        Returns:
            enhanced: Enhanced image
        """
        try:
            clahe = cv2.createCLAHE(clipLimit=clip_limit, tileGridSize=(tile_size, tile_size))
            enhanced = clahe.apply(image)
            return enhanced
        except Exception as e:
            if self.verbose:
                print(f"✗ Lỗi trong enhance_contrast: {e}")
            return None

    def apply_threshold(self, image, threshold_value=127, method='binary'):
        """
        Áp dụng thresholding để tạo ảnh nhị phân
        
        Args:
            image: Input grayscale image
            threshold_value: Threshold value
            method: 'binary', 'binary_inv', 'trunc', 'tozero', 'tozero_inv'
            
        Returns:
            binary: Binary image
        """
        try:
            methods = {
                'binary': cv2.THRESH_BINARY,
                'binary_inv': cv2.THRESH_BINARY_INV,
                'trunc': cv2.THRESH_TRUNC,
                'tozero': cv2.THRESH_TOZERO,
                'tozero_inv': cv2.THRESH_TOZERO_INV,
            }

            method_flag = methods.get(method, cv2.THRESH_BINARY)
            _, binary = cv2.threshold(image, threshold_value, 255, method_flag)
            return binary
        except Exception as e:
            if self.verbose:
                print(f"✗ Lỗi trong apply_threshold: {e}")
            return None
