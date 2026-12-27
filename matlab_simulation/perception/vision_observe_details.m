function out = vision_observe_details(img)
%VISION_OBSERVE_DETAILS Line-for-line MATLAB port of control/vision.py
%(observe_details & observe).
%
%   Detects dark black-tape runs along scanline row = floor(0.85 * H)
%   (0-based), selects the adjacent pair bracketing the image center
%   mid = (W - 1) / 2, and returns pixel error normalized to 320 px:
%     error = ((a + b)/2 - mid) * 320 / W
%
%   All pixel coordinates in `out.row`, `out.centers`, and `out.pair` use
%   the exact 0-based convention of vision.py for bit-identical parity.

    out = struct( ...
        'error', nan, ...
        'valid', false, ...
        'row', 0, ...
        'centers', [], ...
        'pair', []);

    if isempty(img) || ndims(img) ~= 3 || size(img, 3) ~= 3
        return;
    end

    [h, w, ~] = size(img);
    row0 = floor(0.85 * h);      % 0-based row (153 for h=180)
    out.row = row0;
    if w < 32 || h < 10
        return;
    end

    row_rgb = img(row0 + 1, :, :); % 1-based MATLAB row index (154 for h=180)
    max_rgb = max(row_rgb, [], 3);
    dark = (max_rgb < 65);         % 1 x w logical

    if sum(dark) > 0.45 * w
        return;
    end

    % Scan contiguous dark runs (exact match to vision.py lines 15-23)
    centers = [];
    a = -1; % -1 represents Python None
    dark_ext = [dark, false];
    for idx = 1:(w + 1)
        x0 = idx - 1; % 0-based column index (0 .. w)
        on = dark_ext(idx);
        if on && a < 0
            a = x0;
        end
        if ~on && a >= 0
            run_len = x0 - a;
            if a > 0 && x0 < w && run_len >= 1 && run_len <= 0.1 * w
                centers(end + 1) = (a + x0 - 1) / 2.0; %#ok<AGROW>
            end
            a = -1;
        end
    end

    mid = (w - 1) / 2.0;
    out.valid = true;
    out.centers = centers;

    % Find adjacent tape pairs bracketing image center
    for i = 1:(numel(centers) - 1)
        ca = centers(i);
        cb = centers(i + 1);
        if ca < mid && mid < cb && (cb - ca) > 0.15 * w && (cb - ca) < 0.95 * w
            out.pair = [ca, cb];
            out.error = ((ca + cb) / 2.0 - mid) * 320.0 / w;
            break;
        end
    end
end
