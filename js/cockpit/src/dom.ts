export function node<K extends keyof HTMLElementTagNameMap>(tag: K, text?: string, className?: string) {
	const el = document.createElement(tag);
	if (text !== undefined) el.textContent = text;
	if (className) el.className = className;
	return el;
}

export function button(text: string, click: () => void, className?: string) {
	const el = node("button", text, className);
	el.type = "button";
	el.onclick = click;
	return el;
}

export function message(error: unknown) {
	return error instanceof Error ? error.message : String(error);
}
