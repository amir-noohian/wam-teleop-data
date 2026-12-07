"use strict";

const element = (id) => document.getElementById(id);
const plot = { left: 54, right: 14, top: 12, bottom: 34 };
const palette = { blue: "#75c5ff", amber: "#ffc877", grid: "#2a3949", text: "#abbccc" };
const counts = new Intl.NumberFormat();
let episode;
let frameIndex = 0;
let playing = false;
let animation;
let playStart;
let lastPaint;

const seconds = (value) => value.toFixed(2) + " s";
const readable = (value, precision = 3) => value == null ? "—" : value.toFixed(precision);

function nearestFrame(time) {
  const times = episode.frameTime;
  let low = 0;
  let high = times.length;
  while (low < high) {
    const middle = Math.floor((low + high) / 2);
    if (times[middle] < time) low = middle + 1;
    else high = middle;
  }
  if (low === 0) return 0;
  if (low === times.length || time - times[low - 1] <= times[low] - time) return low - 1;
  return low;
}

function armSeries() {
  const suffix = "_" + element("signal").value + "_" + element("joint").value;
  return [episode.state["leader" + suffix], episode.state["follower" + suffix]];
}

function extent(series) {
  let lower = Infinity;
  let upper = -Infinity;
  for (const values of series) {
    for (const value of values) {
      if (value == null) continue;
      lower = Math.min(lower, value);
      upper = Math.max(upper, value);
    }
  }
  return [lower, upper];
}

function draw(canvas, series, units, limits) {
  const width = canvas.clientWidth;
  const height = canvas.clientHeight;
  if (width <= plot.left + plot.right || height <= plot.top + plot.bottom) return;
  const pixelRatio = window.devicePixelRatio || 1;
  canvas.width = Math.round(width * pixelRatio);
  canvas.height = Math.round(height * pixelRatio);
  const ctx = canvas.getContext("2d");
  ctx.scale(pixelRatio, pixelRatio);
  const graphWidth = width - plot.left - plot.right;
  const graphHeight = height - plot.top - plot.bottom;

  let [lower, upper] = extent(series);
  if (limits) {
    [lower, upper] = limits;
  } else if (!Number.isFinite(lower)) {
    [lower, upper] = [-1, 1];
  } else {
    const padding = Math.max((upper - lower) * 0.08, 0.005);
    lower -= padding;
    upper += padding;
  }
  const x = (time) => plot.left + time / episode.duration * graphWidth;
  const y = (value) => plot.top + (upper - value) / (upper - lower) * graphHeight;
  ctx.font = "11px system-ui";
  ctx.fillStyle = palette.text;
  ctx.strokeStyle = palette.grid;
  ctx.textBaseline = "middle";

  const precision = Math.max(2, Math.min(4, Math.ceil(-Math.log10((upper - lower) / 4))));
  for (let tick = 0; tick <= 4; tick++) {
    const value = lower + (upper - lower) * tick / 4;
    const row = y(value);
    ctx.beginPath();
    ctx.moveTo(plot.left, row);
    ctx.lineTo(width - plot.right, row);
    ctx.stroke();
    ctx.textAlign = "right";
    ctx.fillText(value.toFixed(precision), plot.left - 6, row);
  }
  ctx.textAlign = "center";
  for (let tick = 0; tick <= 4; tick++) {
    const time = episode.duration * tick / 4;
    ctx.fillText(time.toFixed(1), x(time), height - 22);
  }
  ctx.fillText("Time (s)", plot.left + graphWidth / 2, height - 7);
  ctx.save();
  ctx.translate(8, plot.top + graphHeight / 2);
  ctx.rotate(-Math.PI / 2);
  ctx.fillText(units, 0, 0);
  ctx.restore();

  ctx.save();
  ctx.beginPath();
  ctx.rect(plot.left, plot.top, graphWidth, graphHeight);
  ctx.clip();
  series.forEach((values, line) => {
    ctx.beginPath();
    ctx.strokeStyle = line === 0 ? palette.blue : palette.amber;
    ctx.lineWidth = 1.6;
    ctx.setLineDash(line === 0 ? [] : [5, 3]);
    let previous;
    values.forEach((value, index) => {
      if (value == null) {
        previous = undefined;
        return;
      }
      const col = x(episode.stateTime[index]);
      if (previous === undefined) ctx.moveTo(col, y(value));
      else {
        if (limits && line === 1) ctx.lineTo(col, y(previous));
        ctx.lineTo(col, y(value));
      }
      previous = value;
    });
    ctx.stroke();
  });
  ctx.restore();
}

function markTime() {
  for (const id of ["arms", "gripper"]) {
    const canvas = element(id);
    const width = canvas.clientWidth - plot.left - plot.right;
    const left = plot.left + episode.frameTime[frameIndex] / episode.duration * width;
    canvas.nextElementSibling.style.left = left + "px";
  }
}

function showReadings() {
  const match = episode.matches[frameIndex];
  if (match === null) {
    element("alignment").textContent = "No matched WAM sample";
    element("armValues").textContent = "—";
    element("gripperValues").textContent = "—";
    return;
  }
  const [row, skew] = match;
  const sign = skew > 0 ? "+" : "";
  element("alignment").textContent = "State offset " + sign + skew.toFixed(2) + " ms";
  const [leader, follower] = armSeries();
  const units = element("signal").value === "jp" ? " rad" : " rad/s";
  element("armValues").textContent = "Leader " + readable(leader[row]) + units +
    "  ·  Follower " + readable(follower[row]) + units;

  const state = episode.state;
  const command = { "-1": "Open", "0": "Idle", "1": "Close" }[state.gripper_command[row]] || "—";
  const position = state.gripper_feedback_valid[row] === 1
    ? readable(state.gripper_pos[row], 2)
    : "Unavailable";
  const fault = state.gripper_fault[row];
  element("gripperValues").textContent = command + "  ·  Position " + position +
    (fault != null && fault >= 0 ? "  ·  Fault " + fault : "");
}

function showFrame(index) {
  frameIndex = Math.max(0, Math.min(index, episode.frameTime.length - 1));
  element("imageStatus").textContent = "";
  element("camera").src = "/frame/" + frameIndex + ".jpg";
  element("timeline").value = frameIndex;
  element("previous").disabled = frameIndex === 0;
  element("next").disabled = frameIndex === episode.frameTime.length - 1;
  element("frameNumber").textContent = "Frame " + counts.format(frameIndex + 1) +
    " of " + counts.format(episode.frameTime.length);
  element("timecode").textContent = seconds(episode.frameTime[frameIndex]) + " / " + seconds(episode.duration);
  markTime();
  showReadings();
}

function pause() {
  playing = false;
  cancelAnimationFrame(animation);
  element("play").textContent = "Play";
}

function tick(now) {
  const target = playStart.time + (now - playStart.wall) / 1000;
  if (target >= episode.frameTime[episode.frameTime.length - 1]) {
    showFrame(episode.frameTime.length - 1);
    pause();
    return;
  }
  if (now - lastPaint >= 65) {
    const frame = nearestFrame(target);
    if (frame !== frameIndex) showFrame(frame);
    lastPaint = now;
  }
  animation = requestAnimationFrame(tick);
}

function chooseFrame(index) {
  pause();
  showFrame(index);
}

function redraw() {
  draw(element("arms"), armSeries(), element("signal").value === "jp" ? "rad" : "rad/s");
  const state = episode.state;
  draw(element("gripper"), [
    state.gripper_pos.map((value, index) => state.gripper_feedback_valid[index] === 1 ? value : null),
    state.gripper_command,
  ], "Value", [-1, 1]);
  markTime();
  showReadings();
}

async function start() {
  const response = await fetch("/episode.json");
  if (!response.ok) throw new Error("Could not load episode data");
  episode = await response.json();

  let largestMotion = -Infinity;
  for (let joint = 1; joint <= 7; joint++) {
    const [low, high] = extent([episode.state["leader_jp_" + joint]]);
    if (high - low > largestMotion) {
      largestMotion = high - low;
      element("joint").value = joint;
    }
  }
  element("task").textContent = episode.task;
  element("episodeName").textContent = episode.name;
  element("duration").textContent = seconds(episode.duration);
  element("samples").textContent = counts.format(episode.stateTime.length);
  element("matches").textContent = counts.format(episode.matchedCount) +
    " / " + counts.format(episode.frameTime.length);
  element("skew").textContent = episode.maxSkew == null ? "—" : episode.maxSkew.toFixed(2) + " ms";
  element("stats").hidden = false;
  element("viewer").hidden = false;
  element("status").hidden = true;

  const timeline = element("timeline");
  timeline.max = episode.frameTime.length - 1;
  timeline.addEventListener("input", () => chooseFrame(Number(timeline.value)));
  element("camera").addEventListener("error", () => {
    element("imageStatus").textContent = "Frame image unavailable";
  });
  element("previous").addEventListener("click", () => chooseFrame(frameIndex - 1));
  element("next").addEventListener("click", () => chooseFrame(frameIndex + 1));
  element("play").addEventListener("click", () => {
    if (playing) {
      pause();
      return;
    }
    if (frameIndex === episode.frameTime.length - 1) showFrame(0);
    playStart = { wall: performance.now(), time: episode.frameTime[frameIndex] };
    lastPaint = 0;
    playing = true;
    element("play").textContent = "Pause";
    animation = requestAnimationFrame(tick);
  });
  for (const id of ["joint", "signal"]) element(id).addEventListener("change", redraw);
  for (const id of ["arms", "gripper"]) {
    element(id).addEventListener("click", (event) => {
      const canvas = element(id);
      const fraction = (event.clientX - canvas.getBoundingClientRect().left - plot.left) /
        (canvas.clientWidth - plot.left - plot.right);
      chooseFrame(nearestFrame(fraction * episode.duration));
    });
  }
  new ResizeObserver(redraw).observe(element("arms"));
  showFrame(0);
  redraw();
}

start().catch((error) => {
  element("viewer").hidden = true;
  element("status").hidden = false;
  element("status").textContent = error.message;
});
