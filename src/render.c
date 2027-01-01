#include "render.h"
#include "cell.h"
#include "modelio.h"
#include "platform.h"
#include "raymath.h"
#include "rlgl.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

static Shader g_shader;
static Material g_mat;
static Mesh g_cyl, g_sph, g_cube, g_cone;
static int g_locView;

static const char *VS =
    "#version 330\n"
    "in vec3 vertexPosition; in vec3 vertexNormal;\n"
    "uniform mat4 mvp; uniform mat4 matModel; uniform mat4 matNormal;\n"
    "out vec3 fragPos; out vec3 fragNormal;\n"
    "void main(){ fragPos = vec3(matModel*vec4(vertexPosition,1.0));\n"
    " fragNormal = normalize(vec3(matNormal*vec4(vertexNormal,0.0)));\n"
    " gl_Position = mvp*vec4(vertexPosition,1.0); }\n";

static const char *FS =
    "#version 330\n"
    "in vec3 fragPos; in vec3 fragNormal;\n"
    "uniform vec4 colDiffuse; uniform vec3 viewPos;\n"
    "out vec4 finalColor;\n"
    "void main(){ vec3 n = normalize(fragNormal); vec3 v = normalize(viewPos-fragPos);\n"
    " if (dot(n,v) < 0.0) n = -n;\n"
    " vec3 L1 = normalize(vec3(0.45,0.30,1.0)); vec3 L2 = normalize(vec3(-0.6,-0.5,0.35));\n"
    " float d = 0.30 + 0.45*max(dot(n,L1),0.0) + 0.15*max(dot(n,L2),0.0) + 0.22*max(dot(n,v),0.0);\n"
    " vec3 h = normalize(L1+v); float s = 0.18*pow(max(dot(n,h),0.0),48.0);\n"
    " finalColor = vec4(min(colDiffuse.rgb*d + vec3(s), vec3(1.0)), colDiffuse.a); }\n";

Matrix to_rl(M4 a) {
    Matrix m = {(float)a.m[0], (float)a.m[1], (float)a.m[2], (float)a.m[3],
                (float)a.m[4], (float)a.m[5], (float)a.m[6], (float)a.m[7],
                (float)a.m[8], (float)a.m[9], (float)a.m[10], (float)a.m[11],
                (float)a.m[12], (float)a.m[13], (float)a.m[14], (float)a.m[15]};
    return m;
}
Vector3 vrl(V3 v) { return (Vector3){(float)v.x, (float)v.y, (float)v.z}; }
Color hexcol(unsigned rgb, unsigned char a) {
    return (Color){(unsigned char)(rgb >> 16), (unsigned char)(rgb >> 8), (unsigned char)rgb, a};
}

void render_init(void) {
    g_shader = LoadShaderFromMemory(VS, FS);
    g_locView = GetShaderLocation(g_shader, "viewPos");
    g_mat = LoadMaterialDefault();
    g_mat.shader = g_shader;
    g_cyl = GenMeshCylinder(1, 1, 28);
    g_sph = GenMeshSphere(1, 14, 22);
    g_cube = GenMeshCube(1, 1, 1);
    g_cone = GenMeshCone(1, 1, 20);
}

void render_shutdown(void) {
    UnloadMesh(g_cyl); UnloadMesh(g_sph); UnloadMesh(g_cube); UnloadMesh(g_cone);
    UnloadShader(g_shader);
}

void begin_lit(Camera3D cam) {
    float vp[3] = {cam.position.x, cam.position.y, cam.position.z};
    SetShaderValue(g_shader, g_locView, vp, SHADER_UNIFORM_VEC3);
}

static void draw_mesh(Mesh m, Matrix T, Color c) {
    g_mat.maps[MATERIAL_MAP_DIFFUSE].color = c;
    DrawMesh(m, g_mat, T);
}

/* macierz obracająca oś +Y na kierunek d */
static Matrix rot_y_to(Vector3 d) {
    Vector3 y = {0, 1, 0};
    float c = Vector3DotProduct(y, d);
    Vector3 ax = Vector3CrossProduct(y, d);
    float s = Vector3Length(ax);
    if (s < 1e-6f) return c > 0 ? MatrixIdentity() : MatrixRotateX(PI);
    return MatrixRotate(Vector3Scale(ax, 1 / s), atan2f(s, c));
}

void draw_cyl(V3 a, V3 b, float radius, Color c) {
    Vector3 A = vrl(a), B = vrl(b), d = Vector3Subtract(B, A);
    float L = Vector3Length(d);
    if (L < 1e-7f) return;
    Matrix T = MatrixMultiply(MatrixMultiply(MatrixScale(radius, L, radius), rot_y_to(Vector3Scale(d, 1 / L))),
                              MatrixTranslate(A.x, A.y, A.z));
    draw_mesh(g_cyl, T, c);
}

static void draw_cone(V3 a, V3 b, float radius, Color c) {
    Vector3 A = vrl(a), B = vrl(b), d = Vector3Subtract(B, A);
    float L = Vector3Length(d);
    if (L < 1e-7f) return;
    Matrix T = MatrixMultiply(MatrixMultiply(MatrixScale(radius, L, radius), rot_y_to(Vector3Scale(d, 1 / L))),
                              MatrixTranslate(A.x, A.y, A.z));
    draw_mesh(g_cone, T, c);
}

void draw_sphere(V3 p, float r, Color c) {
    draw_mesh(g_sph, MatrixMultiply(MatrixScale(r, r, r), MatrixTranslate((float)p.x, (float)p.y, (float)p.z)), c);
}

void draw_box(M4 T, V3 s, Color c) {
    /* raylib: MatrixMultiply(A, B) = najpierw A, potem B (B·A w zapisie kolumnowym) */
    draw_mesh(g_cube, MatrixMultiply(MatrixScale((float)s.x, (float)s.y, (float)s.z), to_rl(T)), c);
}

void draw_ellipsoid(M4 T, V3 r, Color c) {
    draw_mesh(g_sph, MatrixMultiply(MatrixScale((float)r.x, (float)r.y, (float)r.z), to_rl(T)), c);
}

/* ---------------------------------------------------------------- STL */
int stl_load(const char *path, StlMesh *out) {
    memset(out, 0, sizeof *out);
    int ntri;
    float *tri = stl_read(path, &ntri, out->err, sizeof out->err);
    if (!tri) return 0;
    Mesh m = {0};
    m.vertexCount = ntri * 3;
    m.triangleCount = ntri;
    m.vertices = (float *)MemAlloc(sizeof(float) * 9 * ntri);
    m.normals = (float *)MemAlloc(sizeof(float) * 9 * ntri);
    memcpy(m.vertices, tri, sizeof(float) * 9 * ntri);
    for (int i = 0; i < ntri; i++) {
        float *v = tri + 9 * i;
        Vector3 a = {v[0], v[1], v[2]}, b = {v[3], v[4], v[5]}, c = {v[6], v[7], v[8]};
        Vector3 n = Vector3Normalize(Vector3CrossProduct(Vector3Subtract(b, a), Vector3Subtract(c, a)));
        for (int k = 0; k < 3; k++) {
            m.normals[9 * i + 3 * k] = n.x; m.normals[9 * i + 3 * k + 1] = n.y; m.normals[9 * i + 3 * k + 2] = n.z;
        }
    }
    free(tri);
    UploadMesh(&m, false);
    out->mesh = m;
    out->ok = 1;
    out->tris = ntri;
    return 1;
}

static int prim_mesh(const char *spec, StlMesh *out) {
    memset(out, 0, sizeof *out);
    float a = 0.1f, b = 0.1f, c = 0.1f;
    if (!strncmp(spec, "prim:box:", 9)) {
        sscanf(spec + 9, "%f,%f,%f", &a, &b, &c);
        out->mesh = GenMeshCube(a, b, c);
    } else if (!strncmp(spec, "prim:cylinder:", 14)) {
        sscanf(spec + 14, "%f,%f", &a, &b);
        /* raylib: walec wzdłuż +Y od 0; URDF: wzdłuż Z, wyśrodkowany – korekta w macierzy lokalnej */
        out->mesh = GenMeshCylinder(a, b, 24);
    } else if (!strncmp(spec, "prim:sphere:", 12)) {
        sscanf(spec + 12, "%f", &a);
        out->mesh = GenMeshSphere(a, 12, 18);
    } else {
        snprintf(out->err, sizeof out->err, "nieznany prymityw %s", spec);
        return 0;
    }
    out->ok = 1;
    out->tris = out->mesh.triangleCount;
    return 1;
}

void meshes_free(RobotMeshes *rm) {
    for (int i = 0; i < MAX_MESH; i++)
        if (rm->m[i].ok) UnloadMesh(rm->m[i].mesh);
    memset(rm, 0, sizeof *rm);
}

void meshes_load(RobotMeshes *rm, const Robot *r) {
    meshes_free(rm);
    for (int i = 0; i < r->nMesh; i++) {
        const MeshDef *d = &r->mesh[i];
        int ok = !strncmp(d->file, "prim:", 5) ? prim_mesh(d->file, &rm->m[i]) : stl_load(d->file, &rm->m[i]);
        if (!ok) {
            if (!rm->nErr) snprintf(rm->firstErr, sizeof rm->firstErr, "%s", rm->m[i].err);
            rm->nErr++;
        }
    }
    meshes_place(rm, r);
    rm->loaded = 1;
}

void meshes_place(RobotMeshes *rm, const Robot *r) {
    double qz[MAXJ] = {0};
    FK fz;
    robot_fk(r, qz, &fz, 0);
    for (int i = 0; i < r->nMesh; i++) {
        const MeshDef *d = &r->mesh[i];
        if (!rm->m[i].ok) continue;
        int prim = !strncmp(d->file, "prim:", 5);
        int fr = d->frame < 0 ? 0 : d->frame > r->n ? r->n : d->frame;
        M4 M = m4_xyz_rpy(v3_scale(d->xyz, 0.001), v3_scale(d->rpy, DEG));
        M4 L = d->placementZero ? m4_mul(m4_inv_rigid(fz.T[fr]), M) : M;
        double s = d->scale > 0 ? d->scale : 1;
        if (prim) s = 1;
        Matrix S = MatrixScale((float)s, (float)s, (float)s);
        if (!strncmp(d->file, "prim:cylinder:", 14)) {
            float len = 0.1f, rad = 0.05f;
            sscanf(d->file + 14, "%f,%f", &rad, &len);
            /* oś Y → Z i wyśrodkowanie */
            S = MatrixMultiply(MatrixTranslate(0, -len / 2, 0), MatrixRotateX(PI / 2));
        }
        /* raylib: wektory wierszowe – najpierw S, potem L */
        rm->local[i] = MatrixMultiply(S, to_rl(L));
        if (d->hasGripperMove) {
            V3 g = d->placementZero ? m3_mulv(m3_T(m4_rot(fz.T[fr])), d->gripperMove) : d->gripperMove;
            double stroke = r->hasGripper ? r->gripStroke : 0.03;
            rm->gripDir[i] = v3_scale(g, stroke / 2);
        } else rm->gripDir[i] = v3(0, 0, 0);
    }
}

/* ---------------------------------------------------------------- robot */
static Color with_alpha(Color c, float a) { c.a = (unsigned char)(c.a * a); return c; }

void draw_robot(const Robot *r, const RobotMeshes *rm, const double *q, float grip, const DrawOpts *o) {
    FK f;
    robot_fk(r, q, &f, 1);
    float al = o->alpha > 0 ? o->alpha : 1;
    Color cl = with_alpha(hexcol(o->tint ? o->tint : r->colLink, 255), al);
    Color cj = with_alpha(hexcol(o->tint ? o->tint : r->colJoint, 255), al);
    Color ca = with_alpha(hexcol(o->tint ? o->tint : r->colAccent, 255), al);
    Color hi = with_alpha((Color){255, 170, 0, 255}, al);
    int hasMeshes = r->nMesh > 0 && rm && rm->loaded;
    int meshVisible = hasMeshes && o->showMeshes;
    int skel = !meshVisible || o->showSkeleton || r->drawSkeleton;
    int hasMeshGripper = 0;
    if (hasMeshes) for (int i = 0; i < r->nMesh; i++) if (mesh_moves(&r->mesh[i])) hasMeshGripper = 1;
    float rr = (float)link_radius(r);

    if (meshVisible) {
        for (int i = 0; i < r->nMesh; i++) {
            if (!rm->m[i].ok) continue;
            const MeshDef *d = &r->mesh[i];
            int fr = d->frame < 0 ? 0 : d->frame > r->n ? r->n : d->frame;
            M4 base = f.T[fr];
            if (mesh_moves(d)) base = m4_mul(base, mesh_grip_T(r, d, rm->gripDir[i], grip));
            Matrix T = MatrixMultiply(rm->local[i], to_rl(base));
            Color c = with_alpha(hexcol(o->tint ? o->tint : d->color, 255), al);
            if (o->highlightJoint >= 0 && fr == o->highlightJoint + 1) c = hi;
            if (o->hitMask >> fr & 1) c = with_alpha((Color){229, 57, 53, 255}, al);
            draw_mesh(rm->m[i].mesh, T, c);
        }
    }
    if (skel) {
        /* cokół */
        M4 B = f.T[0];
        V3 b0 = m4_pos(B), bz = m4_col(B, 2);
        draw_cyl(v3_sub(b0, v3_scale(bz, 0)), v3_add(b0, v3_scale(bz, rr * 1.2)), rr * 2.6f, cj);
        for (int i = 0; i < r->n; i++) {
            const Link *L = &r->L[i];
            const V3 *p = f.skel[i];
            int np = f.nskel[i];
            Color lc = (o->hitMask >> i & 1) ? with_alpha((Color){229, 57, 53, 255}, al) : (o->highlightJoint == i) ? hi : cl;
            for (int k = 0; k + 1 < np; k++) {
                if (k == L->npre && L->type == JP) continue; /* odcinek ruchu przesuwnego – rysowany niżej */
                if (v3_norm(v3_sub(p[k + 1], p[k])) < 1e-6) continue;
                draw_cyl(p[k], p[k + 1], rr * 0.75f, lc);
                draw_sphere(p[k + 1], rr * 0.75f, lc);
            }
            V3 ax = m3_mulv(m4_rot(f.jf[i]), L->axis), jp = m4_pos(f.jf[i]);
            Color jc = (o->highlightJoint == i) ? hi : (i == 0 ? ca : cj);
            if (L->type == JR) {
                draw_cyl(v3_sub(jp, v3_scale(ax, rr * 1.3)), v3_add(jp, v3_scale(ax, rr * 1.3)), rr * 1.15f, jc);
            } else {
                double stroke = fmax(0.05, L->qlim[1] - L->qlim[0]), qv = q[i] + L->offset;
                M4 S = m4_from_rp(m4_rot(f.jf[i]), jp);
                draw_box(S, v3(rr * 2.2, rr * 2.2, rr * 2.2), ca);
                draw_cyl(v3_add(jp, v3_scale(ax, qv - stroke)), v3_add(jp, v3_scale(ax, qv)), rr * 0.55f, lc);
            }
        }
        /* kołnierz */
        V3 fp = m4_pos(f.flange), fz = m4_col(f.flange, 2);
        V3 last = m4_pos(f.T[r->n]);
        if (v3_norm(v3_sub(fp, last)) > 1e-6) draw_cyl(last, fp, rr * 0.7f, cl);
        draw_cyl(fp, v3_add(fp, v3_scale(fz, rr * 0.35)), rr * 0.9f, ca);
    }
    /* chwytak proceduralny */
    if (!hasMeshGripper && (r->hasGripper || skel)) {
        M4 T[3];
        V3 sz[3];
        gripper_boxes(r, f.flange, grip, T, sz);
        for (int k = 0; k < 3; k++) draw_box(T[k], sz[k], o->hitMask >> (r->n + 1) & 1 ? with_alpha((Color){229, 57, 53, 255}, al) : k ? ca : with_alpha(hexcol(0x4a5059, 255), al));
    }
    if (o->showFrames) {
        for (int i = 0; i <= r->n; i++) draw_frame(f.T[i], o->frameSize, o->frameSize * 0.05f);
        draw_frame(f.tcp, o->frameSize * 1.3f, o->frameSize * 0.06f);
    }
    if (o->showJointAxes) {
        for (int i = 0; i < r->n; i++) {
            V3 ax = m3_mulv(m4_rot(f.jf[i]), r->L[i].axis), jp = m4_pos(f.jf[i]);
            draw_cyl(v3_sub(jp, v3_scale(ax, rr * 4)), v3_add(jp, v3_scale(ax, rr * 4)), rr * 0.12f, (Color){230, 120, 20, 255});
        }
    }
}

void draw_frame(M4 T, float size, float thick) {
    V3 p = m4_pos(T);
    Color cols[3] = {{220, 50, 47, 255}, {60, 170, 60, 255}, {38, 110, 220, 255}};
    for (int k = 0; k < 3; k++) {
        V3 a = m4_col(T, k);
        V3 e = v3_add(p, v3_scale(a, size * 0.8));
        draw_cyl(p, e, thick, cols[k]);
        draw_cone(e, v3_add(p, v3_scale(a, size)), thick * 2.4f, cols[k]);
    }
}

void draw_floor(float extent, float step) {
    rlBegin(RL_LINES);
    int n = (int)(extent / step);
    for (int i = -n; i <= n; i++) {
        float v = i * step;
        Color c = i == 0 ? (Color){150, 156, 166, 255} : (i % 5 == 0 ? (Color){184, 190, 199, 255} : (Color){206, 211, 218, 255});
        rlColor4ub(c.r, c.g, c.b, c.a);
        rlVertex3f(v, -extent, 0); rlVertex3f(v, extent, 0);
        rlVertex3f(-extent, v, 0); rlVertex3f(extent, v, 0);
    }
    rlEnd();
}

void draw_stl(const StlMesh *m, M4 T, float scale, Color c) {
    if (m->ok) draw_mesh(m->mesh, MatrixMultiply(MatrixScale(scale, scale, scale), to_rl(T)), c);
}

ColMesh *stl_colmesh(const StlMesh *m, Matrix local) {
    if (!m->ok || !m->mesh.vertices) return NULL;
    int nt = m->mesh.triangleCount;
    float *v = (float *)malloc(sizeof(float) * 9 * nt);
    for (int i = 0; i < nt * 3; i++) {
        int k = m->mesh.indices ? m->mesh.indices[i] : i;
        Vector3 p = Vector3Transform((Vector3){m->mesh.vertices[3 * k], m->mesh.vertices[3 * k + 1], m->mesh.vertices[3 * k + 2]}, local);
        v[3 * i] = p.x; v[3 * i + 1] = p.y; v[3 * i + 2] = p.z;
    }
    ColMesh *c = colmesh_build(v, nt);
    free(v);
    return c;
}

void colrobot_from_meshes(ColRobot *cr, const RobotMeshes *rm, const Robot *r) {
    colrobot_free(cr);
    for (int i = 0; i < r->nMesh; i++) {
        int fr = r->mesh[i].frame;
        cr->mesh[i] = stl_colmesh(&rm->m[i], rm->local[i]);
        cr->frame[i] = fr < 0 ? 0 : fr > r->n ? r->n : fr;
        cr->gripDir[i] = r->mesh[i].hasGripperMove ? rm->gripDir[i] : v3(0, 0, 0);
    }
    cr->n = r->nMesh;
    colrobot_learn(cr, r);
}
