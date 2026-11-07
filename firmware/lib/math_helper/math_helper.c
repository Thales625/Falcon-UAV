#include "math_helper.h"

#include <math.h>
#include <string.h>

// VECTOR3f
float vector3f_norm(const vector3f_t *v) {
    return sqrtf(v->x*v->x + v->y*v->y + v->z*v->z);
}

void vector3f_normalize(vector3f_t *v) {
    float norm = vector3f_norm(v);

    if (norm > 0.0f) {
        float inv_norm = 1.0f / norm;
        v->x *= inv_norm;
        v->y *= inv_norm;
        v->z *= inv_norm;
    }
}

vector3f_t vector3f_normalized(vector3f_t v) {
    vector3f_normalize(&v);
    return v;
}

float vector3f_dot(const vector3f_t *a, const vector3f_t *b) {
    return a->x*b->x + a->y*b->y + a->z*b->z;
}

vector3f_t vector3f_cross(const vector3f_t *a, const vector3f_t *b) {
    vector3f_t result;

    result.x = a->y * b->z - a->z * b->y;
    result.y = a->z * b->x - a->x * b->z;
    result.z = a->x * b->y - a->y * b->x;

    return result;
}

vector3f_t vector3f_add(const vector3f_t *a, const vector3f_t *b) {
    vector3f_t result = {
        .x = a->x + b->x,
        .y = a->y + b->y,
        .z = a->z + b->z
    };

    return result;
}

vector3f_t vector3f_sub(const vector3f_t *a, const vector3f_t *b) {
    vector3f_t result = {
        .x = a->x - b->x,
        .y = a->y - b->y,
        .z = a->z - b->z
    };

    return result;
}

vector3f_t vector3f_scale(const vector3f_t *v, float scalar) {
    vector3f_t result = {
        .x = v->x * scalar,
        .y = v->y * scalar,
        .z = v->z * scalar
    };

    return result;
}

// QUATERNIONS
float quaternion_norm(const quaternion_t *q) {
    return sqrtf(q->w*q->w + q->x*q->x + q->y*q->y + q->z*q->z);
}

void quaternion_normalize(quaternion_t *q) {
    float norm = quaternion_norm(q);

    if (norm > 0.0f) {
        float inv_norm = 1.0f / norm;
        q->w *= inv_norm;
        q->x *= inv_norm;
        q->y *= inv_norm;
        q->z *= inv_norm;
    }
}

quaternion_t quaternion_conjugate(const quaternion_t *q) {
    quaternion_t result = {
        .w =  q->w,
        .x = -q->x,
        .y = -q->y,
        .z = -q->z
    };

    return result;
}

quaternion_t quaternion_multiply(const quaternion_t *q1, const quaternion_t *q2) {
    quaternion_t result;

    result.w =
        q1->w * q2->w -
        q1->x * q2->x -
        q1->y * q2->y -
        q1->z * q2->z;

    result.x =
        q1->w * q2->x +
        q1->x * q2->w +
        q1->y * q2->z -
        q1->z * q2->y;

    result.y =
        q1->w * q2->y -
        q1->x * q2->z +
        q1->y * q2->w +
        q1->z * q2->x;

    result.z =
        q1->w * q2->z +
        q1->x * q2->y -
        q1->y * q2->x +
        q1->z * q2->w;

    return result;
}

vector3f_t quaternion_rotate_vector(const quaternion_t *q, const vector3f_t *v) {
    quaternion_t v_quat = {
        .w = 0.0f,
        .x = v->x,
        .y = v->y,
        .z = v->z
    };

    quaternion_t q_conj = quaternion_conjugate(q);

    quaternion_t temp = quaternion_multiply(q, &v_quat);

    quaternion_t result = quaternion_multiply(&temp, &q_conj);

    vector3f_t rotated = {
        .x = result.x,
        .y = result.y,
        .z = result.z
    };

    return rotated;
}

void quaternion_to_euler(const quaternion_t *q, float *roll, float *pitch, float *yaw) {
    float sinr_cosp = 2.0f * (q->w * q->x + q->y * q->z);
    float cosr_cosp = 1.0f - 2.0f * (q->x * q->x + q->y * q->y);

    *roll = atan2f(sinr_cosp, cosr_cosp);

    float sinp = 2.0f * (q->w * q->y - q->z * q->x);

    if (fabsf(sinp) >= 1.0f) {
        *pitch = copysignf(M_PI / 2.0f, sinp);
    } else {
        *pitch = asinf(sinp);
    }

    float siny_cosp = 2.0f * (q->w * q->z + q->x * q->y);
    float cosy_cosp = 1.0f - 2.0f * (q->y * q->y + q->z * q->z);

    *yaw = atan2f(siny_cosp, cosy_cosp);
}

// MATRIX NxN
void matrix_n_zero(matrix_n_t M) {
    memset(M, 0, sizeof(matrix_n_t));
}

void matrix_n_identity(matrix_n_t M) {
    matrix_n_zero(M);

    for (int i = 0; i < MAT_N_SIZE; i++) {
        M[i][i] = 1.0f;
    }
}

void matrix_n_copy(const matrix_n_t src, matrix_n_t dst) {
    memcpy(dst, src, sizeof(matrix_n_t));
}

void matrix_n_transpose(const matrix_n_t A, matrix_n_t At) {
    for (int i = 0; i < MAT_N_SIZE; i++) {
        for (int j = 0; j < MAT_N_SIZE; j++) {
            At[j][i] = A[i][j];
        }
    }
}

void matrix_n_add(const matrix_n_t A, const matrix_n_t B, matrix_n_t C) {
    for (int i = 0; i < MAT_N_SIZE; i++) {
        for (int j = 0; j < MAT_N_SIZE; j++) {
            C[i][j] = A[i][j] + B[i][j];
        }
    }
}

void matrix_n_multiply(const matrix_n_t A, const matrix_n_t B, matrix_n_t C) {
    for (int i = 0; i < MAT_N_SIZE; i++) {
        for (int j = 0; j < MAT_N_SIZE; j++) {
            float sum = 0.0f;

            for (int k = 0; k < MAT_N_SIZE; k++) {
                sum += A[i][k] * B[k][j];
            }

            C[i][j] = sum;
        }
    }
}

// NUMERIC UTILITIES
float clampf(float value, float min_value, float max_value) {
    if (value < min_value) {
        return min_value;
    }

    if (value > max_value) {
        return max_value;
    }

    return value;
}

float deg2rad(float deg) {
    return deg * ((float)M_PI / 180.0f);
}

float rad2deg(float rad) {
    return rad * (180.0f / (float)M_PI);
}