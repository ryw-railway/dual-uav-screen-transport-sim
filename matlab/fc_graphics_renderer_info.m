function info = fc_graphics_renderer_info()
%FC_GRAPHICS_RENDERER_INFO Return GPU renderer diagnostics.
%   info = fc_graphics_renderer_info() returns a struct with fields:
%     renderer, hardware_accelerated, device

info = struct();
try
    data = opengl('data');
    info.renderer = char(string(data.Renderer));
    info.hardware_accelerated = logical(data.HardwareSupported);
    info.device = '';
    if isfield(data, 'Vendor')
        info.device = sprintf('%s - %s', data.Vendor, data.Renderer);
    end
catch
    info.renderer = 'unknown';
    info.hardware_accelerated = false;
    info.device = '';
end
end
