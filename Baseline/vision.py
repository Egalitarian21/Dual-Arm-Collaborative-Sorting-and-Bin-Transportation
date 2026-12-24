"""Top-camera color detections on the pickup surface, in world meters."""
import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scene import PARCEL_SIZES


class DetectionError(Exception):
    """A required package cannot be associated with a visible color region."""


def groups(coordinates, gap):
    # Merge parts of the same face split by the tape and the white label.
    order = np.argsort(coordinates)
    return np.split(order, np.flatnonzero(np.diff(coordinates[order]) > gap) + 1)


def detect(image, camera_z, fovy, slot=None):
    """Back-project saturated red/blue regions onto the known package top plane."""
    height, width = image.shape[:2]
    focal_px = height / (2*np.tan(np.deg2rad(fovy)/2))
    scale = (camera_z - .036) / focal_px
    u0, v0 = (width-1)/2, (height-1)/2
    # The pickup area includes the handoff pad but excludes the colored bins.
    x0, x1 = round(u0-.40/scale), round(u0+.40/scale)
    y0, y1 = round(v0-.30/scale), round(v0+.108/scale)
    if slot is not None:
        x0, x1 = [round(u0+(slot[0]+offset)/scale) for offset in (-.060, .060)]
        y0, y1 = [round(v0-(slot[1]+offset)/scale) for offset in (.060, -.060)]
    red, green, blue = image[y0:y1, x0:x1].astype(np.int16).transpose(2, 0, 1)
    masks = [(red > 120) & (red-green > 75) & (red-blue > 75),
             (blue > 120) & (blue-red > 75) & (blue-green > 50)]
    found = []
    for color, mask in enumerate(masks):
        if slot is not None:
            # Thin printed bin outlines lack a solid colored neighborhood.
            # Keep pixel centers of broad patches, even beside an outline.
            radius = round(.004/scale)
            padded = np.pad(mask, radius).astype(np.int32)
            area = np.pad(padded, ((1, 0), (1, 0))).cumsum(0).cumsum(1)
            width_px = 2*radius+1
            hits = (area[width_px:, width_px:] + area[:-width_px, :-width_px]
                    - area[width_px:, :-width_px] - area[:-width_px, width_px:])
            mask = mask & (hits > .62 * width_px**2)
        v, u = np.nonzero(mask)
        if not len(u):
            continue
        u, v = u+x0, v+y0
        for col in groups(u, .019/scale):
            for local in groups(v[col], .019/scale):
                part = col[local]
                if len(part)*scale**2 < .00028:
                    continue
                left, right = int(u[part].min()), int(u[part].max())
                top, bottom = int(v[part].min()), int(v[part].max())
                size = np.array([right-left+1, bottom-top+1])*scale
                if np.any(size < .022) or np.any(size > .060):
                    continue
                # The visible side projects toward the optical axis. The far
                # edge of the top face gives the center using its known width.
                mid = np.array([(left+right)/2-u0, v0-(top+bottom)/2])*scale
                correction = np.clip(size-.036, 0, np.abs(mid)*.036/camera_z)
                xy = mid + np.sign(mid) * correction/2
                found.append((color, xy, (left, top, right, bottom)))
    return found


class Overhead:
    def __init__(self, model):
        self.camera = model.camera('top')
        self.renderer = mj.Renderer(model, 768, 1024)
        self.options = mj.MjvOption()
        self.options.geomgroup[3:] = 0
        self.options.sitegroup[:] = 0
        self.xy = {}
        self.colors = {}
        self.log = []

    def capture(self, data, slot=None):
        self.renderer.update_scene(data, camera='top', scene_option=self.options)
        image = self.renderer.render()
        return image, detect(image, self.camera.pos[2], self.camera.fovy[0], slot)

    def remember(self, data, cube, detection):
        color, xy, _ = detection
        self.xy[cube] = xy
        self.colors[cube] = color
        self.log.append(dict(time_s=round(data.time, 3), cube=cube,
                             color=('red', 'blue')[color], x_m=xy[0], y_m=xy[1]))

    def initial_scan(self, data, bodies, preview):
        image, found = self.capture(data)
        if len(found) != len(bodies):
            raise DetectionError(f'initial detections {len(found)}/{len(bodies)}')
        # Attach simulator IDs solely to keep physics checks and logs aligned.
        # Color, side, lane choice and grasp coordinates all come from the image.
        for detection in found:
            distances = np.linalg.norm(np.asarray(bodies)[:, :2]-detection[1], axis=1)
            cube = int(np.argmin(distances))
            if cube in self.xy or distances[cube] > .04:
                raise DetectionError('ambiguous initial association')
            self.remember(data, cube, detection)
        if preview:
            frame = self.annotate(image, found)
            preview.parent.mkdir(parents=True, exist_ok=True)
            frame.save(preview)

    def annotate(self, image, found):
        frame = Image.fromarray(image)
        draw = ImageDraw.Draw(frame)
        font = ImageFont.load_default(size=15)
        for color, _, box in found:
            x0, y0, x1, y1 = box
            draw.rectangle((x0-4, y0-4, x1+4, y1+4), outline='#10283A', width=2)
            draw.rectangle((x0-4, y0-24, x0+44, y0-4), fill='#10283A')
            draw.text((x0, y0-23), ('RED', 'BLUE')[color], fill='white', font=font)
        return frame

    def reacquire(self, data, cube, expected, excluded=()):
        _, found = self.capture(data, expected if expected[1] < -.11 else None)
        matches = [d for d in found if d[0] == self.colors[cube]
                   and np.linalg.norm(d[1]-expected) < .14
                   and all(np.linalg.norm(d[1]-other) > .04 for other in excluded)]
        if len(matches) != 1:
            raise DetectionError('target obscured or ambiguous')
        self.remember(data, cube, matches[0])


def oriented_box(points):
    """Fit the minimum-area rectangle over a half-degree grid, modulo 90 degrees."""
    angles = np.deg2rad(np.arange(0, 90, .5))
    c, s = np.cos(angles), np.sin(angles)
    x, y = points.T
    along = x[:, None]*c + y[:, None]*s
    across = y[:, None]*c - x[:, None]*s
    extents = np.array([np.ptp(along, axis=0), np.ptp(across, axis=0)])
    j = np.argmin(extents[0]*extents[1])
    axes = np.array([[c[j], s[j]], [-s[j], c[j]]])
    local = points @ axes.T
    center = ((local.max(axis=0) + local.min(axis=0))/2) @ axes
    yaw = angles[j] if extents[0,j] >= extents[1,j] else angles[j] - np.pi/2
    return center, yaw, np.sort(extents[:, j])[::-1]


class ParcelCamera(Overhead):
    """Fit parcel top faces using registered RGB and metric depth."""

    def __init__(self, model):
        super().__init__(model)
        self.sizes = {}
        self.yaws = {}

    def capture(self, data, slot=None):
        self.renderer.update_scene(data, camera='top', scene_option=self.options)
        image = self.renderer.render()
        self.renderer.enable_depth_rendering()
        try:
            depth = self.renderer.render()
        finally:
            self.renderer.disable_depth_rendering()
        height, width = depth.shape
        focal = height / (2*np.tan(np.deg2rad(self.camera.fovy[0])/2))
        origin = np.array([(width-1)/2, (height-1)/2])
        r, g, b = image.astype(np.int16).transpose(2, 0, 1)
        colored = ((r-g > 65) & (r-b > 65)) | ((b-r > 65) & (b-g > 45))
        v, u = np.nonzero(colored)
        elevation = self.camera.pos[2] - depth[v, u]
        found = []
        for size in PARCEL_SIZES:
            # Only horizontal top faces lie at one of the catalog heights.
            mask = np.abs(elevation - size[2]) < .00035
            scale = (self.camera.pos[2] - size[2])/focal
            pixels = np.column_stack((u[mask], v[mask]))
            points = (pixels - origin) * [scale, -scale]
            if slot is None:
                keep = (np.abs(points[:,0]) < .4) & (points[:,1] > -.112) & (points[:,1] < .30)
            else:
                keep = np.max(np.abs(points-slot), axis=1) < .065
            for color in (0, 1):
                chosen = keep & ((b[v[mask],u[mask]] > r[v[mask],u[mask]]) == color)
                cloud = points[chosen]
                if not len(cloud):
                    continue
                for col in groups(cloud[:,0], .012):
                    for local in groups(cloud[col,1], .012):
                        region = cloud[col[local]]
                        if len(region)*scale**2 < .4*size[0]*size[1]:
                            continue
                        xy, yaw, extent = oriented_box(region)
                        if np.max(np.abs(extent-size[:2])) > .005:
                            continue
                        c, s = np.cos(yaw), np.sin(yaw)
                        offsets = np.array([[-1,-1],[1,-1],[1,1],[-1,1]]) * size[:2]/2
                        corners = xy + offsets @ np.array([[c,s],[-s,c]])
                        outline = origin + corners / [scale, -scale]
                        found.append((color, xy, outline, yaw, size))
        return image, found

    def remember(self, data, cube, detection):
        super().remember(data, cube, detection[:3])
        yaw, size = detection[3:]
        self.sizes[cube], self.yaws[cube] = size, yaw
        self.log[-1].update(length_mm=round(size[0]*1000), width_mm=round(size[1]*1000),
                            height_mm=round(size[2]*1000), yaw_deg=round(np.rad2deg(yaw), 2))

    def annotate(self, image, found):
        frame = Image.fromarray(image)
        draw = ImageDraw.Draw(frame)
        font = ImageFont.load_default(size=15)
        draw.rectangle((0, 0, frame.width, 48), fill='#10283A')
        draw.text((18, 14), 'RGB-D   /   Parcel size (mm) and grasp angle (degrees)',
                  fill='white', font=font)
        for _, _, outline, yaw, size in found:
            corners = [tuple(p) for p in outline]
            draw.line(corners+[corners[0]], fill='#10283A', width=2)
            for i in (0, 2):
                a, b = outline[i], outline[i+1]
                draw.line([tuple(.7*a+.3*b), tuple(.3*a+.7*b)], fill='#FFD15C', width=4)
            x, y = outline.mean(axis=0)
            label_x = frame.width/2 + 1.42*(x-frame.width/2)
            label_y = 229 if y < frame.height/2 else 503
            draw.line((x, outline[:,1].min()-2 if y < frame.height/2 else outline[:,1].max()+2,
                       label_x, label_y), fill='#10283A', width=2)
            label = 'x'.join(str(round(v*1000)) for v in size)
            label += f'   {np.rad2deg(yaw):+.1f}°'
            draw.rounded_rectangle((label_x-70,label_y-11,label_x+70,label_y+11), radius=4, fill='#10283A')
            draw.text((label_x,label_y), label, anchor='mm', fill='white', font=font)
        return frame
