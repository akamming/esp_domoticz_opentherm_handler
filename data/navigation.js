document.addEventListener('click', function (event) {
    if (!(navigator.standalone || window.matchMedia('(display-mode: standalone)').matches) ||
        event.defaultPrevented || event.button !== 0 || event.metaKey || event.ctrlKey ||
        event.shiftKey || event.altKey) return;

    const link = event.target.closest('a[href]');
    if (!link || link.hasAttribute('download') || (link.target && link.target !== '_self')) return;

    const url = new URL(link.href, location.href);
    if (url.origin !== location.origin || !/^https?:$/.test(url.protocol)) return;
    event.preventDefault();
    location.assign(url.href);
});

document.addEventListener('DOMContentLoaded', function () {
    const nav = document.querySelector('.page-nav');
    if (!nav) return;
    const select = document.createElement('select');
    select.className = 'settings-button';
    select.setAttribute('aria-label', 'Navigate');
    select.dataset.tip = 'Go to another page';
    const placeholder = new Option('Navigate', '');
    placeholder.disabled = true;
    select.add(placeholder);
    [
        ['index.html', 'Thermostat'],
        ['settings.html', 'Settings'],
        ['debug.html', 'Debug'],
        ['directory.html', 'Directory listing']
    ].forEach(function ([url, label]) {
        select.add(new Option(label, url));
    });
    const page = location.pathname.split('/').pop();
    select.value = page === '' ? 'index.html' : page === 'dir' ? 'directory.html' : page;
    select.addEventListener('change', function () {
        location.assign('/' + select.value);
    });
    nav.appendChild(select);
    if (typeof applyTranslations === 'function') applyTranslations();
});
