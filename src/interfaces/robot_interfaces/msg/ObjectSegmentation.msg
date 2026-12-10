# 边界框位于本帧输入图片像素系；x 向右、y 向下，单位均为像素。
# 物体和楼梯使用相同类别字段，楼梯的 class_name 为 stairs。
string class_name
float32 confidence
float32 center_x
float32 center_y
float32 width
float32 height
# 掩码仅传框内 ROI；全图像素坐标 = ROI 偏移 + mask 内像素坐标。
# mask 为 mono8：255 是当前实例，0 是背景；不同实例允许重叠。
sensor_msgs/RegionOfInterest mask_roi
# 超过消息预算时可以只保留框与 ROI；此时 mask 数据、尺寸和步长为空或零。
sensor_msgs/Image mask
