// Holds periodic updates while the page is hidden or its window has no focus.
const waitingPolls = new Set();

function pageIsActive() {
    return !document.hidden && document.hasFocus();
}

function schedulePoll(task, delay) {
    return setTimeout(function () {
        if (pageIsActive()) task();
        else waitingPolls.add(task);
    }, delay);
}

function resumePolls() {
    if (!pageIsActive()) return;
    const tasks = Array.from(waitingPolls);
    waitingPolls.clear();
    tasks.forEach(function (task) { task(); });
}

window.addEventListener('focus', resumePolls);
document.addEventListener('visibilitychange', resumePolls);
