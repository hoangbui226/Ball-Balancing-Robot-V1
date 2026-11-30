function fov
% What each lens sees of the plate. Drag the slider to change the camera to plate distance.
% Lens angles are diagonal, picture is 4:3 and 160 by 120 pixels. Lens distortion is ignored.

side = 9.5;
ball_r = 2;
lens = [70, 120, 160];          % 70 is the current lens, measured in plate.m
colors = ["r", "b", "m"];

ang = deg2rad(0:60:360);
figure("Name", "fov");
ax = axes("Position", [0.1, 0.2, 0.85, 0.75]);
slider = uicontrol("Style", "slider", "Units", "normalized", "Position", [0.1, 0.05, 0.85, 0.04], ...
    "Min", 5, "Max", 30, "Value", 9.5, "Callback", @(src, ~) draw(src.Value));
draw(slider.Value)

    function draw(d)
        cla(ax)
        hold(ax, "on")
        axis(ax, "equal")
        grid(ax, "on")
        plot(ax, side * cos(ang), side * sin(ang), "k", "LineWidth", 2)
        % Ball at every corner: the worst case the camera must still see.
        for a = ang(1:6)
            rectangle(ax, "Position", [side * cos(a) - ball_r, side * sin(a) - ball_r, 2 * ball_r, 2 * ball_r], ...
                "Curvature", [1, 1], "EdgeColor", [0.5, 0.5, 0.5])
        end
        names = strings(1, numel(lens));
        for i = 1:numel(lens)
            half_diag = d * tand(lens(i) / 2);
            w = 1.6 * half_diag;
            h = 1.2 * half_diag;
            rectangle(ax, "Position", [-w / 2, -h / 2, w, h], "EdgeColor", colors(i), "LineWidth", 1.5)
            ball_px = 2 * ball_r * 160 / w;
            names(i) = sprintf("%d°: %.1f x %.1f cm, ball %.0f px", lens(i), w, h, ball_px);
            text(ax, -w / 2, h / 2, sprintf(" %d°", lens(i)), "Color", colors(i), "VerticalAlignment", "bottom")
        end
        xlim(ax, [-25, 25])
        ylim(ax, [-20, 20])
        xlabel(ax, "cm")
        ylabel(ax, "cm")
        title(ax, [sprintf("camera %.1f cm from plate", d), names])
    end
end
