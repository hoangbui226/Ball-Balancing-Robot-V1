function velocity
% Live plot from the STM32 serial port. Each line is "x y dt".
% x and y are half-pixels. The plate center is 160 140, 10 pixels below the picture center.
% dt is milliseconds since the previous line.
% Close the figure to stop. The serial monitor must be closed first.

port = "COM5";
baud = 115200;

% The last run left the port open in the MATLAB workspace.
evalin("base", "clear s cleanup");

s = serialport(port, baud);
configureTerminator(s, "CR/LF");
s.Timeout = 1;
cleanup = onCleanup(@() delete(s)); %#ok<NASGU>

fig = figure("Name", "velocity");
ax1 = subplot(2, 1, 1);
distLine = animatedline(ax1);
ylabel(ax1, "distance from center (px)")
grid(ax1, "on")

ax2 = subplot(2, 1, 2);
velLine = animatedline(ax2);
xlabel(ax2, "time (s)")
ylabel(ax2, "velocity (px/s)")
grid(ax2, "on")

n = 0;
peak = 0;
t = 0;
have = false;
px = 0;
py = 0;

while ishandle(fig)
    if s.NumBytesAvailable == 0
        pause(0.02)
        continue
    end

    vals = sscanf(readline(s), "%f %f %f");
    if numel(vals) ~= 3
        continue
    end

    x = vals(1);
    y = vals(2);
    dt = vals(3);
    dist = hypot(x - 160, y - 140) / 2;
    t = t + dt / 1000;
    n = n + 1;
    addpoints(distLine, t, dist)

    if have && dt > 0
        step = hypot(x - px, y - py) / 2;
        vel = step * 1000 / dt;
        if vel > peak
            peak = vel;
        end
        addpoints(velLine, t, vel)
    end
    px = x;
    py = y;
    have = true;

    title(ax2, sprintf("samples %d    peak %.1f px/s", n, peak))
    drawnow limitrate
end

here = fileparts(mfilename("fullpath"));
report = sprintf("samples: %d\npeak velocity: %.1f px/s\n", n, peak);
fprintf("%s", report)
fid = fopen(fullfile(here, "report.txt"), "w");
fprintf(fid, "%s", report);
fclose(fid);
end
