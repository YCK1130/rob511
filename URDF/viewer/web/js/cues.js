export const BPM = 113;

const BEAT = 60 / BPM;

export const MOVES = [
  "tuck", "rise_up", "look_around", "ready", "sway_left", "sway_right", "build_up",
  "groove_left", "groove_right", "dip_down", "spin_out", "spin_back", "reach_up",
  "head_shake_left", "head_shake_right", "wave_out", "wave_in", "wag_left", "wag_right", "point",
];

const PATTERNS = {
  intro: { beats: 36, moves: [[0, "tuck"], [8, "rise_up"], [16, "look_around"], [24, "sway_left"], [26, "sway_right"], [28, "sway_left"], [30, "sway_right"], [32, "ready"]] },
  verse: { beats: 4, moves: [[0, "sway_left"], [2, "sway_right"]] },
  pre: { beats: 16, moves: [[0, "build_up"], [4, "look_around"], [8, "build_up"], [12, "ready"]] },
  chorus: {
    beats: 32,
    moves: [
      [0, "groove_left"], [2, "groove_right"], [4, "groove_left"], [6, "dip_down"],
      [8, "groove_left"], [10, "spin_out"], [12, "spin_back"], [14, "reach_up"],
      [16, "groove_right"], [18, "head_shake_left"], [19, "head_shake_right"],
      [20, "groove_left"], [22, "wave_out"], [23, "wave_in"],
      [24, "groove_right"], [26, "wag_left"], [27, "wag_right"], [28, "point"],
    ],
  },
  bridge: { beats: 8, moves: [[0, "groove_left"], [2, "groove_right"], [4, "spin_out"], [6, "spin_back"]] },
  outro: { beats: 8, moves: [[0, "wave_out"], [1, "wave_in"], [2, "wave_out"], [3, "wave_in"], [4, "point"]] },
};

export const SECTIONS = [
  { label: "intro", start: 0.0, pattern: "intro" },
  { label: "verse 1", start: 18.8, pattern: "verse" },
  { label: "pre-chorus 1", start: 35.8, pattern: "pre" },
  { label: "chorus 1", start: 43.0, pattern: "chorus" },
  { label: "chorus 2", start: 60.0, pattern: "chorus" },
  { label: "verse 2", start: 77.0, pattern: "verse" },
  { label: "pre-chorus 2", start: 94.0, pattern: "pre" },
  { label: "chorus 3", start: 102.5, pattern: "chorus" },
  { label: "chorus 4", start: 119.5, pattern: "chorus" },
  { label: "chorus 5", start: 136.5, pattern: "chorus" },
  { label: "bridge", start: 153.5, pattern: "bridge" },
  { label: "pre-chorus 3", start: 187.5, pattern: "pre" },
  { label: "chorus 6", start: 196.0, pattern: "chorus" },
  { label: "outro", start: 211.5, pattern: "outro" },
];

const SONG_END = 213.0;

export function buildCues(sections = SECTIONS) {
  const cues = [];
  sections.forEach((section, index) => {
    const end = index + 1 < sections.length ? sections[index + 1].start : SONG_END;
    const pattern = PATTERNS[section.pattern];
    for (let bar = 0; section.start + bar * pattern.beats * BEAT < end; bar++) {
      for (const [beat, move] of pattern.moves) {
        const t = section.start + (bar * pattern.beats + beat) * BEAT;
        if (t < end) cues.push({ t, move, section: section.label });
      }
    }
  });
  return cues.sort((a, b) => a.t - b.t);
}

export function defaultCues(duration) {
  const end = Number.isFinite(duration) ? duration : SONG_END;
  return buildCues()
    .filter((cue) => cue.t < end)
    .map((cue) => ({ t: Math.round(cue.t * 100) / 100, move: cue.move }));
}

export function cueAt(cues, t) {
  if (!cues.length) return null;
  let low = 0;
  let high = cues.length - 1;
  if (t < cues[0].t) return cues[0];
  while (low < high) {
    const mid = (low + high + 1) >> 1;
    if (cues[mid].t <= t) low = mid;
    else high = mid - 1;
  }
  return cues[low];
}
