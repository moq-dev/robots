import "./element.js";

const params = new URLSearchParams(location.search);
const cockpit = document.querySelector("moq-ros");
const input = document.querySelector("input");
const url = params.get("url");
if (cockpit && input) {
	if (url) {
		input.value = url;
		cockpit.url = url;
		cockpit.archive = params.get("archive") ?? "";
		cockpit.hidden = false;
	}
	document.querySelector("form")?.addEventListener("submit", (event) => {
		event.preventDefault();
		if (input.value !== cockpit.url) cockpit.archive = "";
		cockpit.url = input.value;
		cockpit.hidden = false;
	});
}
