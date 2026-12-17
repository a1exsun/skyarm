// Sealed, single-window development sessions only. No form, listeners on
// input devices, network calls or saved reply. Persist only a tab-local latch.
export function localReply(doc, storage) {
  const used = "skyarm.localReply.used";
  if (storage.getItem(used)) return;
  const row = doc.createElement("div");
  row.className = "local-reply";
  const label = doc.createElement("label");
  label.textContent = "本地答复内容";
  const input = doc.createElement("input");
  input.id = "local-answer";
  label.htmlFor = input.id;
  input.type = "text";
  input.maxLength = 21;
  input.size = 21;
  input.autocomplete = "off";
  input.autocapitalize = "off";
  input.spellcheck = false;
  const confirm = doc.createElement("button");
  confirm.type = "button";
  confirm.textContent = "确认本地答复";
  const help = doc.createElement("span");
  help.textContent = "短码、单号、出口用单个空格分隔。仅在此窗口显示一次。";
  confirm.addEventListener("click", () => {
    if (storage.getItem(used)) return;
    const value = input.value;
    if (value.length !== 21 || !/^[a-f0-9]{8} SA[0-9]{8} [ABCDQ]$/.test(value)) {
      help.textContent = "格式不符。请输入 8 位小写十六进制短码、SA 加 8 位数字、单个出口字母，用空格分隔。";
      return;
    }
    storage.setItem(used, "1");
    const answer = doc.createElement("h2");
    answer.textContent = `本地答复 ${value}`;
    answer.setAttribute("aria-label", answer.textContent);
    input.value = "";
    row.replaceChildren(answer);
  });
  row.append(label, input, confirm, help);
  doc.querySelector("main").before(row);
}
