export const style = `
:host {
	--_bg:var(--color-bg,#0f172a);
	--_surface:var(--color-surface,#131d33);
	--_raised:var(--color-surface-2,#1a2540);
	--_line:var(--color-line-strong,#2c3a57);
	--_ink:var(--color-ink,#eef2f8);
	--_muted:var(--color-ink-3,#8c99b0);
	--_accent:var(--color-accent-ink,#4ade80);
	--_green:var(--color-accent,#22c55e);
	--_stop:var(--color-red-400,#f87171);
	display:block;container-type:inline-size;color-scheme:dark;
	font:14px/1.45 system-ui,sans-serif;color:var(--_ink);
}
:host([hidden]),[hidden] { display:none!important }
* {box-sizing:border-box;min-width:0;overflow-wrap:anywhere}
article {background:var(--_bg);border:1px solid var(--_line);border-radius:16px;overflow:clip}
header,footer,nav,section,form {display:flex;align-items:center;gap:12px;padding:14px 18px;flex-wrap:wrap}
header,footer,aside,details {background:var(--_surface)}
header,nav,details {border-bottom:1px solid var(--_line)}
header strong {letter-spacing:.13em;font-size:12px}
header strong::before {content:"◈";font-size:20px;color:var(--_accent);margin-right:8px;vertical-align:middle}
header span {margin-left:auto;color:var(--_accent)}
small,summary,label,.note {color:var(--_muted);font-size:12px}
button,input,textarea,select {font:inherit;color:inherit;padding:8px 12px;border:1px solid var(--_line);
	border-radius:8px;background:var(--_raised);max-width:100%;accent-color:var(--_green)}
button,summary,select,input[type=range] {cursor:pointer}
button:hover,button[aria-pressed=true] {color:var(--_accent);border-color:var(--_accent)}
button:disabled {opacity:.5;cursor:default}
.primary,.primary:hover {background:var(--_green);color:var(--color-on-accent,#052e14);font-weight:650}
.stop,.stop:hover {margin-left:auto;background:var(--_stop);color:#330913;font-weight:800;padding:12px 20px}
nav input[type=range] {flex:1;padding:0;min-width:90px}
nav input[type=number] {font:12px monospace;width:12ch;padding:6px}
main {display:grid;grid-template-columns:minmax(0,1fr) minmax(260px,32%);min-height:240px}
.grid {display:grid;gap:8px;padding:10px;align-content:start;grid-template-columns:repeat(auto-fit,minmax(min(100%,320px),1fr))}
.grid:empty {display:grid;place-content:center;color:var(--_muted);min-height:180px}
.grid:empty::before {content:"Waiting for cameras"}
figure {position:relative;aspect-ratio:16/9;margin:0;background:#020617;border-radius:10px;overflow:hidden}
moq-watch,figure canvas {width:100%;height:100%;object-fit:contain}
figcaption,figure small {position:absolute;z-index:2;left:8px;padding:4px 8px;border-radius:5px;
	background:#020617d9;color:#eef2f8;font:12px monospace;max-width:95%;pointer-events:none}
figcaption {top:8px}
figure small {bottom:8px;white-space:pre-wrap}
aside {padding:16px;border-left:1px solid var(--_line)}
h2 {font-size:14px;margin:0 0 10px}
.topics {display:grid;gap:4px;max-height:14rem;overflow:auto}
.topics button {text-align:left;font:13px monospace}
.topics small {display:block;margin-top:4px}
pre {overflow:auto;max-height:16rem;color:var(--_accent);font-size:12px;white-space:pre-wrap}
.charts {max-height:15rem;overflow:auto}
.charts div {display:flex;align-items:center;gap:8px;font:11px monospace}
.charts canvas {width:45%;margin-left:auto}
details,footer {border-top:1px solid var(--_line)}
details {padding:14px 18px}
summary {color:var(--_ink);font-size:14px}
select {margin-top:12px}
fieldset {display:flex;gap:10px;flex-wrap:wrap;border:0;margin:0;padding:0}
label {display:flex;align-items:center;gap:8px}
label input,textarea {background:var(--_bg);color:var(--_ink)}
footer {position:sticky;bottom:0;z-index:3}
.note:empty,footer:empty {display:none}
:host([compact]) article {border-radius:8px}
:host([compact]) :is(header,footer,nav,aside,details) {padding:8px;gap:6px}
:host([compact]) header strong {display:none}
@container (max-width:680px) {
	main {display:block}
	aside {border-left:none;border-top:1px solid var(--_line)}
	.topics {max-height:9rem}
	footer small {max-width:45%}
}
`;
