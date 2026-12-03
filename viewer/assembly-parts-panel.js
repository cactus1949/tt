window.createAssemblyPartsPanel = function ({ partsList, partCaption, getStage }) {
  let partRows = [];
  let hoveredPart;
  let focusedPart;
  let pinnedPart;
  let inspectedPart;

  function showPartSelection() {
    const row = hoveredPart ?? focusedPart ?? pinnedPart;
    if (row === inspectedPart) return;
    inspectedPart = row;
    getStage()?.inspect(row?.keys ?? [], row?.context ?? []);
    partCaption.hidden = !row || !getStage();
    if (row) partCaption.textContent = `${row.name} · ${row.spec}`;
  }

  function showPartList(rows) {
    hoveredPart = focusedPart = pinnedPart = undefined;
    showPartSelection();
    partRows = [];
    const list = document.createElement("ul");
    for (const row of rows) {
      const item = document.createElement("li");
      const element = document.createElement(row.keys.length && getStage() ? "button" : "div");
      element.className = "part-row";
      const name = document.createElement("strong");
      name.textContent = row.name;
      const count = document.createElement("span");
      count.className = "part-count";
      count.textContent = row.count;
      const spec = document.createElement("span");
      spec.className = "part-spec";
      spec.textContent = row.spec;
      element.append(name, count, spec);
      if (row.note) {
        const note = document.createElement("span");
        note.className = "part-note";
        note.textContent = row.note;
        element.append(note);
      }
      if (element.tagName === "BUTTON") {
        element.type = "button";
        element.setAttribute("aria-pressed", "false");
        element.addEventListener("pointerenter", event => {
          if (event.pointerType === "touch") return;
          hoveredPart = row;
          showPartSelection();
        });
        element.addEventListener("pointerleave", () => {
          hoveredPart = undefined;
          showPartSelection();
        });
        element.addEventListener("focus", () => {
          if (!element.matches(":focus-visible")) return;
          focusedPart = row;
          showPartSelection();
        });
        element.addEventListener("blur", () => {
          focusedPart = undefined;
          showPartSelection();
        });
        element.addEventListener("click", () => {
          pinnedPart = pinnedPart === row ? undefined : row;
          for (const part of partRows) {
            if (part.element.tagName === "BUTTON") {
              part.element.setAttribute("aria-pressed", part.row === pinnedPart);
            }
          }
          showPartSelection();
        });
      }
      item.append(element);
      list.append(item);
      partRows.push({ row, element });
    }
    partsList.replaceChildren(list);
  }

  partsList.addEventListener("keydown", event => {
    if (event.key !== "Escape") return;
    hoveredPart = focusedPart = pinnedPart = undefined;
    for (const element of partsList.querySelectorAll("[aria-pressed='true']")) {
      element.setAttribute("aria-pressed", "false");
    }
    showPartSelection();
  });

  return showPartList;
};
