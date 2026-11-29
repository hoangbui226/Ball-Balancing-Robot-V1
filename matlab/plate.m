function plate
% Live ball on the plate. STM32 lines are "x y dt".
% x and y are half-pixels. The plate center is 160 140, 10 pixels below the picture center.
% The picture is 160 by 120 pixels over a 10.6 by 8 cm view.
% Close the figure to stop. The serial monitor must be closed first.

port = "COM5";
baud = 115200;
side = 9.5;
fov_w = 10.6;
fov_h = 8;
ball_r = 2;

evalin("base", "clear s cleanup");

s = serialport(port, baud);
configureTerminator(s, "CR/LF");
s.Timeout = 1;
cleanup = onCleanup(@() delete(s)); %#ok<NASGU>

ang = deg2rad(0:60:360);
hex_x = side * cos(ang);
hex_y = side * sin(ang);
plate_w = round(2 * side * 160 / fov_w);
plate_h = round(sqrt(3) * side * 120 / fov_h);

fig = figure("Name", "plate");
hold on
axis equal
plot(hex_x, hex_y, "k", "LineWidth", 2)
rectangle("Position", [-fov_w / 2, -fov_h / 2, fov_w, fov_h], "EdgeColor", "r", "LineWidth", 1.5)
ball = rectangle("Position", [-ball_r, -ball_r, 2 * ball_r, 2 * ball_r], ...
    "Curvature", [1, 1], "FaceColor", [0.15, 0.15, 0.15], "EdgeColor", "none");
plot(0, 0, "+r")
text(0, 9.6, sprintf("plate %d x %d px", plate_w, plate_h), "HorizontalAlignment", "center")
xlim([-12, 12])
ylim([-11, 11])
xlabel("cm")
ylabel("cm")
title("waiting")
grid on

while ishandle(fig)
    if s.NumBytesAvailable == 0
        pause(0.02)
        continue
    end

    vals = sscanf(readline(s), "%f %f %f");
    if numel(vals) ~= 3
        continue
    end

    % Image y grows downward. Plot y grows upward, so the top of the
    % figure is the top of the camera picture.
    x_px = vals(1) / 2 - 80;
    y_px = -(vals(2) / 2 - 70);
    cx = x_px * (fov_w / 160);
    cy = y_px * (fov_h / 120);
    set(ball, "Position", [cx - ball_r, cy - ball_r, 2 * ball_r, 2 * ball_r])
    title(sprintf("x %.1f px    y %.1f px", x_px, y_px))
    drawnow limitrate
end
end
