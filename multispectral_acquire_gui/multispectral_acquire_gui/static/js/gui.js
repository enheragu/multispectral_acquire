/**
 * Camera GUI front end (both rigs), HITOS layout. The page is rendered with
 * one stats group and one image card per stream; images arrive over MJPEG
 * (<img src="/stream/...">) and this script only applies the 'update_data'
 * stats that the back end emits every second.
 */
(function () {
    'use strict';

    // ── Utilities ────────────────────────────────────────────────────────
    function showToast(message, type, ms) {
        var container = document.getElementById('toast-container');
        var toast = document.createElement('div');
        toast.className = 'toast ' + (type || 'info');
        toast.textContent = message;
        container.appendChild(toast);
        setTimeout(function () {
            toast.style.opacity = '0';
            setTimeout(function () { toast.remove(); }, 300);
        }, ms || 3500);
    }

    function setText(root, selector, text) {
        var el = root.querySelector(selector);
        if (el && el.textContent !== text) el.textContent = text;
    }

    function setLevel(el, level, text, title) {
        el.setAttribute('data-level', level || 'unknown');
        if (el.textContent !== text) el.textContent = text;
        if (el.title !== (title || '')) el.title = title || '';
    }

    function statusKey(label) {
        return String(label || 'idle').toLowerCase().replace(/[^a-z]+/g, '-').replace(/^-|-$/g, '');
    }

    function clock(unix) {
        return unix ? new Date(unix * 1000).toLocaleTimeString([], { hour12: false }) : '';
    }

    // ── Recording controls ───────────────────────────────────────────────
    // The rig's recording owner answers; the badge follows its topic
    function postRecording(path, button) {
        button.disabled = true;
        fetch(path, { method: 'POST', cache: 'no-store' })
            .then(function (r) { return r.json(); })
            .then(function (res) { showToast(res.message || (res.success ? 'OK' : 'Failed'), res.success ? 'success' : 'error'); })
            .catch(function () { showToast('No answer from the GUI server', 'error'); })
            .then(function () { button.disabled = false; });
    }

    // ── Header ───────────────────────────────────────────────────────────
    function renderRecording(rec) {
        var badge = document.getElementById('recording-status');
        badge.setAttribute('data-status', statusKey(rec.status));
        badge.textContent = rec.status;
        badge.title = rec.detail || '';
    }

    function renderStorage(st) {
        var title = st.known ? 'Dataset disk: ' + (st.status || '?') : 'No message from the storage monitor yet';
        if (st.stale) title = 'No storage_info from the storage monitor for a while: is it running? '
            + 'Last status: ' + (st.status || '?');
        if (st.detail) title += ' — ' + st.detail;
        if (st.total_gb != null) title += '\n' + st.free_gb + ' of ' + st.total_gb + ' GB free on ' + (st.mount || '?');
        if (st.writable === false) title += '\nNot writable: nothing is being written';
        setLevel(document.getElementById('storage-status'), st.level, st.text, title);
    }

    // ── Stats strip and session line ─────────────────────────────────────
    function renderStats(s, saved) {
        var group = document.querySelector('.stat-group[data-stream="' + s.key + '"]');
        if (!group) return;
        group.classList.toggle('flowing', s.flowing);
        setText(group, '.stat-hz', s.flowing && s.hz > 0 ? s.hz.toFixed(2) : '—');
        setText(group, '.stat-frames', s.frames ? String(s.frames) : '—');
        setText(group, '.stat-saved', saved);
    }

    function renderSession(se) {
        var folder = document.getElementById('session-folder');
        setText(document, '#session-folder', se.name || 'unknown');
        folder.title = se.folder ? se.folder : 'No ~output_path parameter of the session metadata node '
            + '(capture not running?)';

        var last = se.last_frame ? 'last frame ' + se.last_frame + (se.last_unix ? ' at ' + clock(se.last_unix) : '') : '';
        setText(document, '#session-last', last ? '· ' + last : '');

        var nw = document.getElementById('session-not-written');
        var reasons = Object.keys(se.not_written || {});
        var total = reasons.reduce(function (n, r) { return n + se.not_written[r]; }, 0);
        nw.hidden = !total;
        setText(document, '#session-not-written', total ? '· ' + total + ' not written' : '');
        nw.title = reasons.map(function (r) { return r + ': ' + se.not_written[r]; }).join('\n');

        document.getElementById('session').title = se.counting
            ? 'Frames decided by the master buffer handler (~frame_record) seen by this GUI since '
              + clock(se.since) + ' (start of this GUI or of the session); not written = frames dropped '
              + 'while recording was on'
            : 'No ~frame_record_topic configured: frames are not counted';
    }

    // ── Image cards ──────────────────────────────────────────────────────
    function renderCard(s) {
        var card = document.querySelector('.image-card[data-stream="' + s.key + '"]');
        if (!card) return;
        card.classList.toggle('stalled', !s.flowing && s.frames > 0);
        var title = card.querySelector('.stream-title');
        if (title.title !== s.topic) title.title = s.topic;
        var sync = s.sync || { level: 'unknown', text: 'sync', title: '' };
        setLevel(card.querySelector('.sync-pill'), sync.level, sync.text,
                 s.name + ' — ' + s.topic + (sync.title ? '\n' + sync.title : ''));
    }

    function render(data) {
        if (data.recording) renderRecording(data.recording);
        if (data.storage) renderStorage(data.storage);
        var se = data.session || {};
        if (data.session) renderSession(se);
        var saved = se.counting ? String(se.recorded) : '—';
        (data.streams || []).forEach(function (s) {
            renderStats(s, saved);
            renderCard(s);
        });
        var select = document.getElementById('lidar-topic-select');
        if (select && data.lidar && document.activeElement !== select && select.value !== data.lidar.topic) {
            select.value = data.lidar.topic;
        }
    }

    // ── Start-up ─────────────────────────────────────────────────────────
    document.addEventListener('DOMContentLoaded', function () {
        if (window.SharedUiCore) SharedUiCore.initThemeToggle();

        var socket = io();
        socket.on('update_data', render);
        socket.on('disconnect', function () {
            renderRecording({ status: 'DISCONNECTED', detail: 'Lost the connection to the GUI server' });
        });

        var start = document.getElementById('start-btn');
        var stop = document.getElementById('stop-btn');
        start.addEventListener('click', function () { postRecording('/start', start); });
        stop.addEventListener('click', function () { postRecording('/stop', stop); });

        // Sync detail on tap / Enter too (phones show no tooltips)
        document.querySelectorAll('.sync-pill').forEach(function (pill) {
            function show() {
                var level = pill.getAttribute('data-level');
                showToast(pill.title, level === 'bad' ? 'error' : level === 'warn' ? 'warning' : 'info', 8000);
            }
            pill.addEventListener('click', show);
            pill.addEventListener('keydown', function (e) { if (e.key === 'Enter' || e.key === ' ') { e.preventDefault(); show(); } });
        });

        var select = document.getElementById('lidar-topic-select');
        if (select) {
            select.addEventListener('change', function () {
                socket.emit('change_lidar_topic', { topic: select.value });
                showToast('LiDAR preview: ' + select.options[select.selectedIndex].text, 'info');
            });
        }
    });
})();
