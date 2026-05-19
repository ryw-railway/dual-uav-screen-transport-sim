function stride = fc_app_preview_stride(frameCount)
%FC_APP_PREVIEW_STRIDE Return slider preview frame stride for responsive dragging.

frameCount = max(1, double(frameCount));
stride = max(1, ceil(frameCount / 160));
end
