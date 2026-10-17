const EPSILON = 0.05;

function round(value, places) {
  const scale = 10 ** places;
  return Math.round(value * scale) / scale;
}

function formatTime(seconds) {
  const minutes = Math.floor(seconds / 60);
  return `${minutes}:${(seconds - minutes * 60).toFixed(2).padStart(5, "0")}`;
}

function label(move) {
  return move.replaceAll("_", " ");
}

function slug(text) {
  return text.trim().toLowerCase().replace(/[^a-z0-9]+/g, "_").replace(/^_+|_+$/g, "").slice(0, 40) || "pose";
}

function element(tag, properties = {}, children = []) {
  const node = Object.assign(document.createElement(tag), properties);
  node.append(...children);
  return node;
}

export class ChoreographyEditor {
  constructor({ elements, audio, robot, currentPose, onChange, onSave }) {
    this.ui = elements;
    this.audio = audio;
    this.robot = robot;
    this.currentPose = currentPose;
    this.onChange = onChange;
    this.onSave = onSave;
    this.presets = new Map();
    this.name = null;
    this.cues = [];
    this.rows = [];
    this.activeIndex = -1;
    this.ui.recordPose.onclick = () => this.record();
    this.ui.addPreset.onclick = () => this.addPreset();
    this.ui.saveCues.onclick = () => this.save();
    this.ui.exportCues.onclick = () => this.export();
    this.ui.resetCues.onclick = () => this.setCues(this.defaultCues(), "defaults, not saved");
  }

  setPresets(presets, defaults) {
    this.presets = presets;
    this.defaults = defaults;
    this.ui.presetPick.replaceChildren(...[...presets.keys()].map((move) => element("option", { value: move, textContent: label(move) })));
  }

  defaultCues() {
    const end = Number.isFinite(this.audio.duration) ? this.audio.duration : Infinity;
    return this.defaults(end)
      .filter((cue) => this.presets.has(cue.move))
      .map((cue) => ({ t: cue.t, name: label(cue.move), positions: { ...this.presets.get(cue.move) } }));
  }

  fileName() {
    return `${this.name}_${this.robot}`;
  }

  async load(name) {
    this.name = name;
    try {
      const response = await fetch(`/choreography/${this.fileName()}.json`, { cache: "no-store" });
      if (response.ok) return this.setCues((await response.json()).cues || [], "saved", true);
    } catch {}
    this.setCues(this.defaultCues(), "defaults, not saved");
  }

  setCues(cues, state, clean = false) {
    this.cues = cues
      .filter((cue) => Number.isFinite(cue.t) && cue.positions && typeof cue.positions === "object")
      .map((cue) => ({ t: round(Math.max(0, cue.t), 2), name: String(cue.name || "pose"), positions: { ...cue.positions } }));
    this.changed(state, clean);
  }

  changed(state = "unsaved changes", clean = false) {
    this.cues.sort((a, b) => a.t - b.t);
    this.ui.saveState.textContent = state;
    this.ui.saveState.classList.toggle("dirty", !clean);
    this.render();
    this.onChange();
  }

  nextName() {
    const taken = new Set(this.cues.map((cue) => cue.name));
    let index = 1;
    while (taken.has(`pose ${index}`)) index++;
    return `pose ${index}`;
  }

  notice(text) {
    this.ui.saveState.textContent = text;
    this.ui.saveState.classList.add("dirty");
  }

  record() {
    const positions = this.currentPose();
    if (!Object.keys(positions).length) return this.notice("no joint states from the runtime");
    this.cues.push({ t: round(this.audio.currentTime || 0, 2), name: this.nextName(), positions });
    this.changed();
  }

  addPreset() {
    const move = this.ui.presetPick.value;
    if (!this.presets.has(move)) return this.notice("presets not loaded from the runtime");
    this.cues.push({ t: round(this.audio.currentTime || 0, 2), name: label(move), positions: { ...this.presets.get(move) } });
    this.changed();
  }

  render() {
    this.activeIndex = -1;
    this.rows = this.cues.map((cue, index) => {
      const now = element("button", { className: "icon", textContent: "⏱", title: "Move this keyframe to the current song time" });
      now.onclick = () => {
        cue.t = round(this.audio.currentTime || 0, 2);
        this.changed();
      };
      const time = element("input", { type: "number", min: "0", step: "0.01", value: cue.t.toFixed(2), title: "Time in seconds" });
      time.onchange = () => {
        const value = Number(time.value);
        if (Number.isFinite(value)) cue.t = round(Math.max(0, value), 2);
        this.changed();
      };
      const name = element("input", { type: "text", value: cue.name, title: "Name" });
      name.onchange = () => {
        cue.name = name.value.trim() || cue.name;
        this.changed();
      };
      const go = element("button", { className: "icon", textContent: "◎", title: "Go to this keyframe" });
      go.onclick = () => {
        this.audio.pause();
        this.audio.currentTime = cue.t;
      };
      const overwrite = element("button", { className: "icon", textContent: "⤓", title: "Replace with the pose on screen" });
      overwrite.onclick = () => {
        const positions = this.currentPose();
        if (!Object.keys(positions).length) return this.notice("no joint states from the runtime");
        cue.positions = positions;
        this.changed();
      };
      const remove = element("button", { className: "icon", textContent: "✕", title: "Delete" });
      remove.onclick = () => {
        this.cues.splice(index, 1);
        this.changed();
      };
      return element("li", { className: "cue" }, [now, time, name, go, overwrite, remove]);
    });
    this.ui.cueList.replaceChildren(...this.rows);
    if (!this.rows.length) this.ui.cueList.append(element("li", { className: "empty", textContent: "No keyframes yet." }));
  }

  highlight(songTime) {
    this.ui.nowLabel.textContent = formatTime(songTime);
    let index = -1;
    for (let i = 0; i < this.cues.length && this.cues[i].t <= songTime; i++) index = i;
    if (index === this.activeIndex) return;
    this.rows[this.activeIndex]?.classList.remove("active");
    this.rows[index]?.classList.add("active");
    this.activeIndex = index;
  }

  cueAt(songTime) {
    let found = this.cues[0] || null;
    for (const cue of this.cues) {
      if (cue.t <= songTime) found = cue;
      else break;
    }
    return found;
  }

  stateName(cue) {
    return `k${this.cues.indexOf(cue) + 1}_${slug(cue.name)}`;
  }

  fsmDocument() {
    const names = this.cues.map((cue) => this.stateName(cue));
    const states = this.cues.map((cue, index) => {
      const joints = Object.keys(cue.positions).sort();
      return {
        name: names[index],
        target: { joint_names: joints, positions: joints.map((joint) => cue.positions[joint]) },
        epsilon: EPSILON,
        transitions: names.map((other) => ({ name: `to_${other}`, next_state: other })),
      };
    });
    return states.length ? { initial_state: names[0], states } : null;
  }

  document() {
    return { audio: this.audio.dataset.file || `${this.name}.mp3`, robot: this.robot, cues: this.cues };
  }

  async save() {
    if (!this.name) return this.notice("no song loaded yet");
    this.ui.saveState.textContent = "saving…";
    try {
      const response = await fetch(`/choreography/${this.fileName()}.json`, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: `${JSON.stringify(this.document(), null, 1)}\n`,
      });
      if (!response.ok) throw new Error(await response.text());
      await this.onSave(this.fileName(), this.fsmDocument());
      this.ui.saveState.textContent = "saved";
      this.ui.saveState.classList.remove("dirty");
    } catch (error) {
      this.ui.saveState.textContent = `save failed: ${error.message}`;
    }
  }

  export() {
    const blob = new Blob([`${JSON.stringify(this.document(), null, 1)}\n`], { type: "application/json" });
    const link = element("a", { href: URL.createObjectURL(blob), download: `${this.fileName()}.json` });
    link.click();
    URL.revokeObjectURL(link.href);
  }
}
