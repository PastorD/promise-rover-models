const arrows = {ArrowUp:'w', ArrowDown:'s', ArrowLeft:'a', ArrowRight:'d'};

// Steering changes the wheel angles independently of throttle. A spin
// overrides both axes and sets the drive direction itself.
export function manualCommand(keys) {
  if (keys.has('q') || keys.has('e')) {
    const direction = Number(keys.has('q')) - Number(keys.has('e'));
    return {angle: null, direction, label: direction > 0 ? 'Spin left' : direction < 0 ? 'Spin right' : 'Brake'};
  }
  const direction = Number(keys.has('w')) - Number(keys.has('s'));
  const angle = 30 * (Number(keys.has('a')) - Number(keys.has('d')));
  const label = direction > 0 ? 'Forward' : direction < 0 ? 'Reverse' : 'Steer';
  return {angle, direction, label: angle ? label + (angle > 0 ? ' left' : ' right') : direction ? label : 'Brake'};
}

export function driveKeys(panel, onChange, pause) {
  const buttons = [...panel.querySelectorAll('button[data-key]')];
  // Track sources separately so releasing one finger or an alias key
  // cannot cancel another held input.
  const held = new Map();
  function update() {
    const keys = new Set(held.values());
    for (const button of buttons) button.classList.toggle('active', keys.has(button.dataset.key));
    onChange(keys.size ? manualCommand(keys) : null);
  }
  function release(source) {
    if (held.delete(source)) update();
  }
  function clear() {
    held.clear();
    for (const button of buttons) button.classList.remove('active');
  }
  window.addEventListener('keydown', event => {
    if (event.metaKey || event.altKey || event.ctrlKey || event.isComposing) return;
    const arrow = arrows[event.key];
    if (event.target.matches('textarea, [contenteditable], input:not([type=range],[type=checkbox])')) return;
    if (arrow && event.target.matches('select, input[type=range]')) return;
    const key = arrow || event.key.toLowerCase();
    if (!buttons.some(b => b.dataset.key === key)) return;
    event.preventDefault();
    if (event.repeat) return;
    held.set(event.code || event.key, key);
    update();
  });
  window.addEventListener('keyup', event => release(event.code || event.key));
  for (const button of buttons) {
    button.oncontextmenu = e => e.preventDefault();
    button.onpointerdown = e => {
      if (e.button !== 0) return;
      e.preventDefault();
      button.setPointerCapture(e.pointerId);
      held.set(e.pointerId, button.dataset.key);
      update();
    };
    button.onpointerup = button.onpointercancel = button.onlostpointercapture = e => release(e.pointerId);
  }
  window.addEventListener('blur', pause);
  document.addEventListener('visibilitychange', () => { if (document.hidden) pause(); });
  return clear;
}
