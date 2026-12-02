from PyQt6.QtCore import Qt
from PyQt6.QtOpenGLWidgets import QOpenGLWidget
from PyQt6.QtGui import QQuaternion
from PyQt6.QtWidgets import QVBoxLayout, QLabel

from OpenGL import GL
import numpy as np

from .base.widget import Widget
from telemetry_store import TelemetryStore

VERTEX_SHADER = """
    #version 330 core
    layout (location = 0) in vec2 aPos;
    out vec2 vUV;
    void main() {
        vUV = aPos;
        gl_Position = vec4(aPos, 0.0, 1.0);
    }
"""

FRAGMENT_SHADER = """
    #version 330 core
    in vec2 vUV;
    out vec4 FragColor;

    uniform mat3 uRotation;
    uniform float uAspect;

    float sdSegment(vec2 p, vec2 a, vec2 b) {
        vec2 pa = p - a, ba = b - a;
        float h = clamp(dot(pa, ba) / dot(ba, ba), 0.0, 1.0);
        return length(pa - ba * h);
    }

    float sdDigit(vec2 p, int d) {
        if (abs(p.x) > 0.6 || abs(p.y) > 0.9) return 1.0;

        // bitmask of 7 segments: Top, TopL, TopR, Mid, BotL, BotR, Bot
        int masks[10] = int[10](
            0x77, // 0: 1110111
            0x24, // 1: 0100100
            0x5D, // 2: 1011101
            0x6D, // 3: 1101101
            0x2E, // 4: 0101110
            0x6B, // 5: 1101011
            0x7B, // 6: 1111011
            0x25, // 7: 0100101
            0x7F, // 8: 1111111
            0x6F  // 9: 1101111
        );
        int m = masks[clamp(d, 0, 9)];
        float dist = 1.0;

        float w = 0.35;
        float h = 0.65;

        if ((m & 1)  != 0) dist = min(dist, sdSegment(p, vec2(-w,  h), vec2( w,  h))); // Top
        if ((m & 2)  != 0) dist = min(dist, sdSegment(p, vec2(-w,  h), vec2(-w, 0.0))); // Top-Left
        if ((m & 4)  != 0) dist = min(dist, sdSegment(p, vec2( w,  h), vec2( w, 0.0))); // Top-Right
        if ((m & 8)  != 0) dist = min(dist, sdSegment(p, vec2(-w, 0.0), vec2( w, 0.0))); // Middle
        if ((m & 16) != 0) dist = min(dist, sdSegment(p, vec2(-w, 0.0), vec2(-w, -h))); // Bot-Left
        if ((m & 32) != 0) dist = min(dist, sdSegment(p, vec2( w, 0.0), vec2( w, -h))); // Bot-Right
        if ((m & 64) != 0) dist = min(dist, sdSegment(p, vec2(-w, -h), vec2( w, -h))); // Bottom

        return dist;
    }

    float sdNumber(vec2 p, int num) {
        float d = 1.0;
        float spacing = 1.05;

        if (num >= 100) {
            int c = num / 100;
            int dz = (num / 10) % 10;
            int u = num % 10;
            d = min(d, sdDigit(p - vec2(-spacing, 0.0), c));
            d = min(d, sdDigit(p, dz));
            d = min(d, sdDigit(p - vec2(spacing, 0.0), u));
        } else if (num >= 10) {
            int dz = num / 10;
            int u = num % 10;
            d = min(d, sdDigit(p - vec2(-spacing * 0.5, 0.0), dz));
            d = min(d, sdDigit(p - vec2(spacing * 0.5, 0.0), u));
        } else {
            d = min(d, sdDigit(p, num));
        }
        return d;
    }

    void main() {
        // aspect ratio fix
        vec2 uv = vUV;
        if (uAspect > 1.0) {
            uv.x *= uAspect;
        } else {
            uv.y /= uAspect;
        }

        float r2 = dot(uv, uv);
        if (r2 > 1.0) {
            FragColor = vec4(0.0, 0.0, 0.0, 0.0);
            return;
        }

        float z = sqrt(1.0 - r2);
        vec3 normal = normalize(vec3(uv.x, uv.y, z));
        vec3 dir = uRotation * normal;

        // colors
        vec3 skyColor = vec3(0.12, 0.45, 0.78);
        vec3 groundColor = vec3(0.65, 0.32, 0.12);
        vec3 color = dir.y >= 0.0 ? skyColor : groundColor;

        // angles
        float pitch = asin(clamp(dir.y, -1.0, 1.0)); // -PI/2 to PI/2
        float yaw = atan(dir.x, dir.z);              // -PI   to PI

        // pitch lines
        float pitchStep = 3.14159265 / 12.0;
        float pitchGrid = abs(fract(pitch / pitchStep + 0.5) - 0.5);
        float pitchLine = smoothstep(0.03, 0.01, pitchGrid);

        // yaw lines
        float yawStep = 3.14159265 / 4.0;
        float yawGrid = abs(fract(yaw / yawStep + 0.5) - 0.5);
        float yawLine = smoothstep(0.02, 0.005, yawGrid) * (1.0 - abs(dir.y));

        // thicker horizon line
        float horizon = smoothstep(0.025, 0.008, abs(dir.y));

        // combine lines
        float lines = max(max(pitchLine, yawLine) * 0.5, horizon);
        color = mix(color, vec3(1.0), lines);

        // text
        float textMask = 0.0;

        // heading numbers
        float yawDeg = mod(degrees(yaw) + 360.0, 360.0);
        float sector = floor((yawDeg + 22.5) / 45.0);
        int headingVal = int(mod(sector * 45.0, 360.0));
        float localYaw = radians(yawDeg - sector * 45.0);

        vec2 headingUV = vec2(localYaw, pitch - 0.12) * 22.0;
        float dHeading = sdNumber(headingUV, headingVal);
        textMask = max(textMask, smoothstep(0.16, 0.08, dHeading));

        // pitch numbers
        float pitchDegAbs = abs(degrees(pitch));
        if (pitchDegAbs > 20.0 && pitchDegAbs < 70.0) {
            float pSector = floor((pitchDegAbs + 15.0) / 30.0) * 30.0;
            float localPitch = radians(pitchDegAbs - pSector);

            float yaw90 = radians(mod(yawDeg + 45.0, 90.0) - 45.0);
            vec2 pitchUV = vec2(yaw90 - 0.08, localPitch) * 26.0;
            float dPitch = sdNumber(pitchUV, int(pSector));
            textMask = max(textMask, smoothstep(0.16, 0.08, dPitch));
        }

        // apply text
        color = mix(color, vec3(1.0), textMask * 0.95);

        // border shader
        float shading = smoothstep(1.0, 0.65, r2);
        color *= (0.5 + 0.5 * shading);

        // indicator
        vec2 p = vec2(abs(uv.x), uv.y);
        float wingHoriz = sdSegment(p, vec2(0.07, 0.0), vec2(0.20, 0.0));
        float wingChev  = sdSegment(p, vec2(0.00, 0.0), vec2(0.07, -0.05));
        float centerDot = length(uv);

        float planeDist = min(min(wingHoriz, wingChev), centerDot - 0.006);
        float outlineMask = smoothstep(0.016, 0.012, planeDist);
        float fillMask    = smoothstep(0.010, 0.006, planeDist);

        color = mix(color, vec3(0.05, 0.05, 0.05), outlineMask);
        color = mix(color, vec3(1.0, 0.80, 0.0), fillMask);

        // smooth navball border
        float r = sqrt(r2);
        float edgeAlpha = smoothstep(1.0, 0.985, r);

        FragColor = vec4(color * edgeAlpha, edgeAlpha);
    }
"""

class NavballGLCanvas(QOpenGLWidget):
    def __init__(self, parent=None):
        super().__init__(parent)

        self.setSizePolicy(self.sizePolicy().Policy.Expanding, self.sizePolicy().Policy.Expanding)

        self.pitch = 0.0
        self.yaw = 0.0
        self.roll = 0.0
        self.program = None
        self.vao = None
        self.vbo = None

        parent = self.parentWidget()
        if parent:
            color = parent.palette().color(parent.backgroundRole())
            self.bg_color = (color.redF(), color.greenF(), color.blueF())
        else:
            self.bg_color = (0.12, 0.12, 0.12)

    def initializeGL(self):
        GL.glEnable(GL.GL_BLEND)
        GL.glBlendFunc(GL.GL_SRC_ALPHA, GL.GL_ONE_MINUS_SRC_ALPHA)

        vs = GL.glCreateShader(GL.GL_VERTEX_SHADER)
        GL.glShaderSource(vs, VERTEX_SHADER)
        GL.glCompileShader(vs)

        # detect compiling errors
        if not GL.glGetShaderiv(vs, GL.GL_COMPILE_STATUS):
            print("Error on Vertex Shader:", GL.glGetShaderInfoLog(vs).decode())
            return

        fs = GL.glCreateShader(GL.GL_FRAGMENT_SHADER)
        GL.glShaderSource(fs, FRAGMENT_SHADER)
        GL.glCompileShader(fs)

        # detect compiling errors
        if not GL.glGetShaderiv(fs, GL.GL_COMPILE_STATUS):
            print("Error on Fragment Shader:", GL.glGetShaderInfoLog(fs).decode())
            return

        self.program = GL.glCreateProgram()
        GL.glAttachShader(self.program, vs)
        GL.glAttachShader(self.program, fs)
        GL.glLinkProgram(self.program)

        # fullscreen quad
        vertices = np.array([
            -1.0, -1.0,
             1.0, -1.0,
            -1.0,  1.0,
             1.0,  1.0,
        ], dtype=np.float32)

        self.vao = GL.glGenVertexArrays(1)
        self.vbo = GL.glGenBuffers(1)
        GL.glBindVertexArray(self.vao)
        GL.glBindBuffer(GL.GL_ARRAY_BUFFER, self.vbo)
        GL.glBufferData(GL.GL_ARRAY_BUFFER, vertices.nbytes, vertices, GL.GL_STATIC_DRAW)
        GL.glVertexAttribPointer(0, 2, GL.GL_FLOAT, GL.GL_FALSE, 0, None)
        GL.glEnableVertexAttribArray(0)

    def paintGL(self):
        GL.glClearColor(*self.bg_color, 1.0)
        GL.glClear(GL.GL_COLOR_BUFFER_BIT)
        GL.glUseProgram(self.program)

        # compute and send aspect ratio
        w = self.width()
        h = max(1, self.height())
        aspect = float(w) / float(h)
        loc_aspect = GL.glGetUniformLocation(self.program, "uAspect")
        GL.glUniform1f(loc_aspect, aspect)

        # convert Euler to rotation matrix
        q = QQuaternion.fromEulerAngles(self.pitch, self.yaw, self.roll)
        rot_matrix = q.toRotationMatrix()
        mat_data = np.array(rot_matrix.data(), dtype=np.float32)

        loc = GL.glGetUniformLocation(self.program, "uRotation")
        GL.glUniformMatrix3fv(loc, 1, GL.GL_FALSE, mat_data)

        GL.glBindVertexArray(self.vao)
        GL.glDrawArrays(GL.GL_TRIANGLE_STRIP, 0, 4)

class NavballWidget(Widget):
    def __init__(self, title:str, telemetry_store:TelemetryStore, roll_key, pitch_key, yaw_key, **kwargs):
        kwargs.setdefault("interval", 16e-3) # default interval
        super().__init__(title, **kwargs)

        self.setMinimumSize(240, 310)
        self.setSizePolicy(self.sizePolicy().Policy.Expanding, self.sizePolicy().Policy.Expanding)

        self.store = telemetry_store

        self.roll_key = roll_key
        self.pitch_key = pitch_key
        self.yaw_key = yaw_key

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)

        # OpenGL canvas
        self._canvas = NavballGLCanvas(self)
        layout.addWidget(self._canvas)

        # text info
        self.lbl = QLabel()
        self.lbl.setStyleSheet("""
            QLabel {
                font-family: Monospace;
                font-size: 14px;
                font-weight: bold;
                color: white;
            }
        """)
        self.lbl.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.lbl.setText(" ROLL --°\nPITCH --°\n  YAW --°")
        layout.addWidget(self.lbl)

    def tick(self): # polling
        roll = self.store.get(self.roll_key, -1)
        pitch = self.store.get(self.pitch_key, -1)
        yaw = self.store.get(self.yaw_key, -1)

        if roll is None or pitch is None or yaw is None: return

        rad_2_deg = 180.0/3.14159265
        roll *= rad_2_deg
        pitch *= rad_2_deg
        yaw *= rad_2_deg

        THRESHOLD = 0.05
        if abs(roll-self._canvas.roll)<THRESHOLD and abs(pitch-self._canvas.pitch)<THRESHOLD and abs(yaw-self._canvas.yaw)<THRESHOLD:
            return

        # update text
        self.lbl.setText(f" ROLL {roll:05.1f}°\nPITCH {pitch:05.1f}°\n  YAW {yaw:05.1f}°")

        # update OpenGL canvas
        self._canvas.roll = roll
        self._canvas.pitch = pitch
        self._canvas.yaw = yaw

        self._canvas.update()
