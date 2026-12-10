# 与叠加图共用源图时间戳和光学 frame_id，不使用推理完成时间。
std_msgs/Header header
uint32 image_width
uint32 image_height
# false 对应原始畸变图片；true 对应去畸变图片。
bool rectified
# 无目标时发布空数组；数组下标仅在当前帧有效，不是跟踪 ID。
ObjectSegmentation[] objects
