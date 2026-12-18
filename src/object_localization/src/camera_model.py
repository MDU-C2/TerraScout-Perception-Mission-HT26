#Will receive a perfect simulated OAK-D pointcloud
#And output a noisy version

import numpy as np

# Parameters are taken from: https://github.com/luxonis/luxonis-isaac-sim/blob/main/README.md 
# section 5.1 and under: Depth Sensor Simulation Parameters

noiseMean = 0.25
noiseSigma = 0.2

focalLengthPixel = 805
baseline = 0.075 #(in meters)

minDepth = 0.6
maxDepth = 12

maxDisparityPixel = 95

# Systematic depth bias per meter, derived from the parameters above
biasConstant = noiseMean / (focalLengthPixel * baseline)

# For visibility checks
minVisibleDistance = 0.8  
maxVisibleDistance = 6.0
maxHorizontalAngle = np.deg2rad(33)
maxVerticalAngle = np.deg2rad(27)

#My own
#randomRemoval = 0.02
 
def simRealDepth(perfect_cloud):

    noisy = perfect_cloud.copy()

    #Will add both random and systematic depth error
    # Gazebo's sensor is attached to oakd_link (base FLU); forward depth is +X.
    disparities = focalLengthPixel * baseline / noisy[:, :, 0]
    disparities += np.random.normal(noiseMean, noiseSigma, size=disparities.shape)
    noisy[:, :, 0] = focalLengthPixel * baseline / disparities

    # Remove points outside the simulated camera range.
    depth = noisy[:, :, 0]

    invalid = (depth < minDepth) | (depth > maxDepth)
    noisy[invalid] = np.nan

    #TODO
    #Remove from sharper edges?

    #TODO
    #Randomly remove?

    return noisy

def removeBias(noisy_cloud):
    """Inverse of the systematic part of simRealDepth.
    Z = Z' / (1 - c*Z'), with c = noiseMean / (f*b).
    The random part is left untouched. NaN points stay NaN."""
    corrected = noisy_cloud.copy()
    Zp = corrected[:, :, 0]
    corrected[:, :, 0] = Zp / (1 - biasConstant * Zp)
    return corrected

def isVisible(position, camera_position, R_world_robot):

    x, y, z = R_world_robot.T @ (np.asarray(position) - camera_position)

    if not minVisibleDistance <= x <= maxVisibleDistance:
        return False

    horizontal_angle = np.arctan2(y, x)
    vertical_angle = np.arctan2(z, x)

    return (
        abs(horizontal_angle) <= maxHorizontalAngle
        and abs(vertical_angle) <= maxVerticalAngle
    )