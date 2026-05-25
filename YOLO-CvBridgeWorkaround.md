# YOLO — CvBridgeWorkaround

`YOLO_gstreamer.py` constructs `sensor_msgs/Image` messages manually from the raw numpy buffer instead of using `cv_bridge.CvBridge.cv2_to_imgmsg()`.

Source: `src/gregor_application/nodes/YOLO_gstreamer.py` lines 55-57. Comment: `# Manual Image construction (no CvBridge) — sidesteps a numpy/cv_bridge ABI crash on this deployment. See wiki: YOLO/CvBridgeWorkaround.`

## The crash

On the Raspberry Pi deployment (Jazzy + Gregor Docker image), importing `cv_bridge` and calling `cv2_to_imgmsg()` with a numpy array segfaults. The root cause is an ABI mismatch between the numpy version `cv_bridge` was compiled against inside the ROS apt package and the numpy version installed in the container at runtime. The segfault occurs inside `cv_bridge`'s C extension during the array protocol call.

## The fix

Instead of passing through `cv_bridge`, the node builds the `Image` message fields directly:

```python
msg = Image()
msg.header.stamp = self.get_clock().now().to_msg()
msg.header.frame_id = 'camera_link'
msg.height = annotated.shape[0]
msg.width = annotated.shape[1]
msg.encoding = ENCODING          # 'bgr8'
msg.is_bigendian = False
msg.step = 3 * annotated.shape[1]
msg.data = annotated.tobytes()
self._image_pub.publish(msg)
```

Source: `YOLO_gstreamer.py` lines 94-103.

`annotated.tobytes()` serialises the numpy array to a bytes object without any C extension call. The `sensor_msgs/Image` wire format for `bgr8` is simply `height × step` bytes with `step = 3 × width`, which is exactly what `tobytes()` produces for a contiguous `(H, W, 3)` uint8 array.

## Scope

This workaround is only in `YOLO_gstreamer.py`. Other nodes that process images (`thermal_processing.py`) use different serialisation paths and were not affected.

## Related pages

| Page | Relation |
|---|---|
| [Packages](Packages) | gregor_application node inventory |
| [Development Guide](Development-Guide) | style guide notes on workaround comments |
