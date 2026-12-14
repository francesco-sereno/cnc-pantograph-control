function [thetaA_min, thetaA_max, thetaB_min, thetaB_max] = find_operating_space(detJ_input_fun, tol, res)
    % 1. Generate the grid.
    t_vec = linspace(-pi/2, pi/2, res);
    [TA, TB] = meshgrid(t_vec, t_vec);
    
    % 2. Compute the determinant map.
    % Discard small imaginary residuals.
    Z = abs(real(detJ_input_fun(TA, TB))); 
    BW = Z > tol;

    % 3. Erode the feasible region to leave a boundary margin.
    % Use Image Processing Toolbox if available.
    try
        se = strel('disk', round(res/50)); % Margin of 2 percent.
        BW_eroded = imerode(BW, se);
    catch
        % Otherwise use convolution.
        k_size = round(res/40);
        kernel = ones(k_size, k_size);
        BW_eroded = conv2(double(BW), kernel, 'same') > (sum(kernel(:)) - 1);
    end
    
    % Fall back to the original mask if erosion removes all points.
    if ~any(BW_eroded(:)), BW_eroded = BW; end

    % 4. Find the largest rectangle in the eroded mask.
    maxArea = 0;
    bestRectInd = [1 1 0 0];
    heights = zeros(1, res);
    
    for r = 1:res
        % Update histogram heights for this row.
        heights = (heights + 1) .* BW_eroded(r, :);
        
        % Find the widest rectangle at each candidate height.
        [area, x_start, w, h] = max_rect_in_histogram(heights);
        
        if area > maxArea
            maxArea = area;
            bestRectInd = [x_start, r - h + 1, w, h];
        end
    end

    % 5. Convert indices to angles.
    thetaA_min = t_vec(bestRectInd(1));
    thetaA_max = t_vec(bestRectInd(1) + bestRectInd(3) - 1);
    thetaB_min = t_vec(bestRectInd(2));
    thetaB_max = t_vec(bestRectInd(2) + bestRectInd(4) - 1);
end

function [max_a, x_start, best_w, best_h] = max_rect_in_histogram(h)
    n = length(h);
    stack = [];
    max_a = 0; x_start = 1; best_w = 0; best_h = 0;
    i = 1;
    while i <= n + 1
        current_h = 0;
        if i <= n, current_h = h(i); end
        
        if isempty(stack) || h(stack(end)) <= current_h
            stack(end+1) = i;
            i = i + 1;
        else
            tp = stack(end); 
            stack(end) = [];
            if isempty(stack), w = i - 1;
            else, w = i - stack(end) - 1;
            end
            
            area = h(tp) * w;
            if area > max_a
                max_a = area;
                best_h = h(tp);
                best_w = w;
                if isempty(stack), x_start = 1;
                else, x_start = stack(end) + 1;
                end
            end
        end
    end
end
