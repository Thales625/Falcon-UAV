from .widget import Widget

class WidgetManager:
    def __init__(self):
        self.widgets = []

    def register(self, widget: Widget):
        self.widgets.append(widget)

    def tick(self, now):
        for widget in self.widgets:
            if widget.interval is None: continue
            if not widget.active: continue
            if now - widget._last_update < widget.interval: continue
            if not widget.persistent and not widget.isVisible(): continue

            widget._last_update = now

            widget.tick()
