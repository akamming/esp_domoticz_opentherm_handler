const fileList = document.getElementById('fileList');
const fileStatus = document.getElementById('fileStatus');
let files = [];

function renderFiles() {
    fileList.replaceChildren();
    files.forEach(function (file) {
        const row = document.createElement('li');
        row.className = 'file-row';
        const details = document.createElement('div');
        details.className = 'file-details';
        const link = document.createElement('a');
        link.href = file.name.split('/').map(encodeURIComponent).join('/');
        link.textContent = file.name;
        link.dataset.tip = t('Open this file');
        const size = document.createElement('div');
        size.textContent = t('{size} bytes', { size: file.size });
        details.append(link, size);
        const actions = document.createElement('div');
        actions.className = 'file-actions';
        const rename = document.createElement('button');
        rename.className = 'settings-button';
        rename.textContent = t('Rename');
        rename.setAttribute('aria-label', t('Rename {name}', { name: file.name }));
        rename.dataset.tip = t('Give this file a new name');
        rename.addEventListener('click', () => renameFile(file.name));
        const remove = document.createElement('button');
        remove.className = 'settings-button settings-button-danger';
        remove.textContent = t('Delete');
        remove.setAttribute('aria-label', t('Delete {name}', { name: file.name }));
        remove.dataset.tip = t('Permanently delete this file');
        remove.addEventListener('click', () => deleteFile(file.name));
        actions.append(rename, remove);
        row.append(details, actions);
        fileList.appendChild(row);
    });
}

async function loadFiles() {
    try {
        const response = await fetch('/api/files', { cache: 'no-store' });
        if (!response.ok) throw new Error('HTTP ' + response.status);
        const result = await response.json();
        if (!Array.isArray(result) || result.some(file =>
            !file || typeof file.name !== 'string' || typeof file.size !== 'number')) {
            throw new Error(t('Invalid file list'));
        }
        files = result;
        renderFiles();
        fileStatus.textContent = files.length ? '' : t('No files found.');
        return true;
    } catch (error) {
        console.error('Could not load files:', error);
        files = [];
        renderFiles();
        fileStatus.textContent = t('Could not load files: {error}', { error: error.message });
        return false;
    }
}

async function changeFile(endpoint, body) {
    try {
        const response = await fetch(endpoint, {
            method: 'POST',
            headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify(body)
        });
        const message = await response.text();
        if (!response.ok) throw new Error(t(message) || 'HTTP ' + response.status);
        if (await loadFiles()) fileStatus.textContent = t(message);
    } catch (error) {
        console.error('File operation failed:', error);
        fileStatus.textContent = t('File operation failed: {error}', { error: error.message });
    }
}

function renameFile(path) {
    const name = prompt(t('New filename:'), path.substring(path.lastIndexOf('/') + 1));
    if (name === null) return;
    if (!name || name.includes('/') || name.includes('\\') || name === '.' || name === '..') {
        fileStatus.textContent = t('Invalid filename');
        return;
    }
    changeFile('/api/rename', { path: path, name: name });
}

function deleteFile(path) {
    if (confirm(t('Delete {name}?', { name: path }))) changeFile('/api/delete', { path: path });
}

document.addEventListener('languagechange', renderFiles);
loadFiles();

async function checkBackendConnection() {
    const controller = new AbortController();
    const timeout = setTimeout(() => controller.abort(), 4000);
    try {
        const response = await fetch('/info', { cache: 'no-store', signal: controller.signal });
        if (!response.ok) throw new Error('HTTP ' + response.status);
        const info = await response.json();
        if (!info || typeof info !== 'object' || Array.isArray(info)) throw new Error('Invalid device info');
        setBackendConnected(true);
    } catch (error) {
        console.error('Could not check device connection:', error);
        setBackendConnected(false);
    } finally {
        clearTimeout(timeout);
        schedulePoll(checkBackendConnection, 5000);
    }
}
checkBackendConnection();
