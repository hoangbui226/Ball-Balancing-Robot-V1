function pid
% Live PID response from the STM32 serial port. Each line is "x y dt".
% x and y are half-pixels. The plate center is 160 140, 10 pixels below the picture center.
% dt is milliseconds since the previous line.
% Error is in pixels. Zero is the setpoint.
% Dashed lines at +/-5 px are the controller deadband (10 half-pixels).
% Close the figure to stop. The serial monitor must be closed first.

port = "COM5";
baud = 115200;
window = 10; % seconds visible. The axis scrolls; it does not rescale.

% The last run left the port open in the MATLAB workspace.
evalin("base", "clear s cleanup");

s = serialport(port, baud);
configureTerminator(s, "CR/LF");
s.Timeout = 1;
cleanup = onCleanup(@() delete(s)); %#ok<NASGU>

fig = figure("Name", "pid");
ax = axes(fig);
exLine = animatedline(ax, "Color", [0.00 0.45 0.74]);
eyLine = animatedline(ax, "Color", [0.85 0.33 0.10]);
yline(ax, 0, "k-");
yline(ax, 5, "k--");
yline(ax, -5, "k--");
xlabel(ax, "time (s)")
ylabel(ax, "error (px)")
legend(ax, "error x", "error y", "setpoint", "deadband", "Location", "northeast")
grid(ax, "on")
xlim(ax, [0, window])
ylim(ax, [-80, 80])
ax.XLimMode = "manual";
ax.YLimMode = "manual";

n = 0;
t = 0;

while ishandle(fig)
    if s.NumBytesAvailable == 0
        pause(0.02)
        continue
    end

    vals = sscanf(readline(s), "%f %f %f");
    if numel(vals) ~= 3
        continue
    end

    ex = (vals(1) - 160) / 2;
    ey = (vals(2) - 140) / 2;
    t = t + vals(3) / 1000;
    n = n + 1;
    addpoints(exLine, t, ex)
    addpoints(eyLine, t, ey)

    if t > window
        xlim(ax, [t - window, t])
    end
    title(ax, sprintf("samples %d    ex %.1f px    ey %.1f px", n, ex, ey))
    drawnow limitrate
end
end
