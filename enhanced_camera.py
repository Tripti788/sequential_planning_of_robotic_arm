import pybullet as p
import numpy as np
import time
import cv2

class EnhancedWorkspaceCamera:
    """
    Enhanced workspace camera with better error handling for HDF5 recording
    """
    def __init__(self, 
                 position=[1.0, -0.8, 0.7],
                 target=[0.0, 0.0, 0.1],
                 width=320,
                 height=240,
                 fov=60,
                 near=0.1,
                 far=10.0,
                 debug=False):
        
        self.position = position
        self.target = target
        self.width = width
        self.height = height
        self.fov = fov
        self.near = near
        self.far = far
        self.debug = debug
        self.capture_count = 0
        
        print(f"🎥 Enhanced camera initialized: {width}x{height} resolution")
    
    def capture_image(self):
        """
        Capture RGB image with robust error handling
        """
        self.capture_count += 1
        retry_count = 0
        max_retries = 3
        
        while retry_count < max_retries:
            try:
                # Force synchronization
                p.stepSimulation()
                
                # Compute view matrix
                view_matrix = p.computeViewMatrix(
                    cameraEyePosition=self.position,
                    cameraTargetPosition=self.target,
                    cameraUpVector=[0, 0, 1]
                )
                
                # Compute projection matrix
                proj_matrix = p.computeProjectionMatrixFOV(
                    fov=self.fov,
                    aspect=self.width / self.height,
                    nearVal=self.near,
                    farVal=self.far
                )
                
                # Capture image with timeout protection
                start_time = time.time()
                width, height, rgba, depth, segm = p.getCameraImage(
                    width=self.width,
                    height=self.height,
                    viewMatrix=view_matrix,
                    projectionMatrix=proj_matrix,
                    renderer=p.ER_BULLET_HARDWARE_OPENGL  # Try hardware renderer first
                )
                capture_time = time.time() - start_time
                
                # Check if image data is valid
                if rgba is None or len(rgba) == 0:
                    if self.debug:
                        print(f"⚠️ Camera: Empty image data (retry {retry_count+1}/{max_retries})")
                    retry_count += 1
                    time.sleep(0.01)  # Short pause before retry
                    continue
                
                # Convert to RGB numpy array
                rgb_array = np.reshape(rgba, (height, width, 4))[:, :, :3]
                
                if rgb_array.shape != (self.height, self.width, 3):
                    if self.debug:
                        print(f"⚠️ Camera: Wrong shape {rgb_array.shape}, expected {(self.height, self.width, 3)}")
                    rgb_array = cv2.resize(rgb_array, (self.width, self.height))
                
                # Log occasionally
                if self.debug and self.capture_count % 100 == 0:
                    print(f"📸 Camera: Capture #{self.capture_count}, shape={rgb_array.shape}, time={capture_time*1000:.1f}ms")
                
                return rgb_array
                
            except Exception as e:
                retry_count += 1
                if self.debug or retry_count >= max_retries:
                    print(f"⚠️ Camera error (retry {retry_count}/{max_retries}): {str(e)}")
                time.sleep(0.01)  # Short pause before retry
        
        # Failed after retries, return dummy image
        print("❌ Camera capture failed after retries, returning dummy image")
        return np.zeros((self.height, self.width, 3), dtype=np.uint8)
    
    def capture_rgbd(self):
        """
        Capture both RGB and depth images
        """
        try:
            # Force synchronization
            p.stepSimulation()
            
            # Compute matrices
            view_matrix = p.computeViewMatrix(
                cameraEyePosition=self.position,
                cameraTargetPosition=self.target,
                cameraUpVector=[0, 0, 1]
            )
            
            proj_matrix = p.computeProjectionMatrixFOV(
                fov=self.fov,
                aspect=self.width / self.height,
                nearVal=self.near,
                farVal=self.far
            )
            
            # Capture image
            width, height, rgba, depth, segm = p.getCameraImage(
                width=self.width,
                height=self.height,
                viewMatrix=view_matrix,
                projectionMatrix=proj_matrix,
                renderer=p.ER_BULLET_HARDWARE_OPENGL
            )
            
            # Process RGB
            rgb_array = np.reshape(rgba, (height, width, 4))[:, :, :3]
            
            # Process depth
            depth_array = np.reshape(depth, (height, width))
            
            return rgb_array, depth_array
            
        except Exception as e:
            print(f"❌ RGBD capture error: {str(e)}")
            # Return dummy data
            rgb_dummy = np.zeros((self.height, self.width, 3), dtype=np.uint8)
            depth_dummy = np.ones((self.height, self.width), dtype=np.float32)
            return rgb_dummy, depth_dummy