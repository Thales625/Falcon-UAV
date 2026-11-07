#ifndef __MATH_HELPER_H__
#define __MATH_HELPER_H__

// VECTOR3f
typedef struct {
    float x;
    float y;
    float z;
} vector3f_t;

float vector3f_norm(const vector3f_t *v);
void vector3f_normalize(vector3f_t *v);
float vector3f_dot(const vector3f_t *a, const vector3f_t *b);
vector3f_t vector3f_cross(const vector3f_t *a, const vector3f_t *b);
vector3f_t vector3f_add(const vector3f_t *a, const vector3f_t *b);
vector3f_t vector3f_sub(const vector3f_t *a, const vector3f_t *b);
vector3f_t vector3f_scale(const vector3f_t *v, float scalar);

// QUATERNIONS
typedef struct {
    float w;
    float x;
    float y;
    float z;
} quaternion_t;

float quaternion_norm(const quaternion_t *q);
void quaternion_normalize(quaternion_t *q);
quaternion_t quaternion_conjugate(const quaternion_t *q);
quaternion_t quaternion_multiply(const quaternion_t *q1, const quaternion_t *q2);
vector3f_t quaternion_rotate_vector(const quaternion_t *q, const vector3f_t *v);
void quaternion_to_euler(const quaternion_t *q, float *roll, float *pitch, float *yaw);

// MATRIX NxN
#define MAT_N_SIZE 13

typedef float matrix_n_t[MAT_N_SIZE][MAT_N_SIZE];

void matrix_n_zero(matrix_n_t M);
void matrix_n_identity(matrix_n_t M);
void matrix_n_copy(const matrix_n_t src, matrix_n_t dst);
void matrix_n_transpose(const matrix_n_t A, matrix_n_t At);
void matrix_n_add(const matrix_n_t A, const matrix_n_t B, matrix_n_t C);
void matrix_n_multiply(const matrix_n_t A, const matrix_n_t B, matrix_n_t C);

// NUMERIC UTILITIES
float clampf(float value, float min_value, float max_value);
float deg2rad(float deg);
float rad2deg(float rad);

#endif /* __MATH_HELPER_H__ */
