#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/rmt_tx.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"
#include "esp_random.h"
#include "led_strip_encoder.h"

#define MATRIX1_GPIO_NUM        2
#define MATRIX2_GPIO_NUM        3
#define MATRIX_WIDTH            8
#define MATRIX_HEIGHT           8
#define MATRIX_LED_COUNT        (MATRIX_WIDTH * MATRIX_HEIGHT)
#define NUM_MATRICES            2
#define LED_STRIP_RMT_RES_HZ    (10 * 1000 * 1000)
#define LDR_ADC_CHANNEL         ADC_CHANNEL_3
#define ANIMATION_DURATION_MS   15000
#define WAIT_BETWEEN_ANIMATIONS_MS 30000
#define LDR_THRESHOLD           500
#define ANIMATION_FPS           50

static const char *TAG = "led_matrix";
static rmt_channel_handle_t led_chan[NUM_MATRICES] = {NULL};
static rmt_encoder_handle_t led_encoder[NUM_MATRICES] = {NULL};
static adc_oneshot_unit_handle_t adc1_handle = NULL;
static bool force_next_animation = false;

// Task synchronization (declarations moved after type definitions)
static SemaphoreHandle_t animation_sync_semaphore = NULL;
static volatile bool animation_running = false;
static volatile bool sync_animation_running = false;

// Sync animation probability (1 in X chance per cycle)
#define SYNC_ANIMATION_PROBABILITY 4
#define SYNC_ANIMATION_DURATION_MS 10000

typedef struct {
    uint8_t r, g, b;
} rgb_t;

typedef enum {
    ANIMATION_BLUE_TO_RED,
    ANIMATION_GREEN_TO_YELLOW,
    ANIMATION_TWO_COLOR_SWITCH,
    ANIMATION_RANDOM_COLORS,
    ANIMATION_SCROLLING_TEXT,
    ANIMATION_SPIRAL,
    ANIMATION_PIXEL_ART,
    ANIMATION_COUNT
} animation_type_t;

typedef enum {
    SYNC_BOUNCING_BALL,
    SYNC_WAVE_PROPAGATION,
    SYNC_LIGHTNING_BOLT,
    SYNC_EXPANDING_CIRCLE,
    SYNC_DATA_TRANSFER,
    SYNC_PENDULUM,
    SYNC_COUNT
} sync_animation_type_t;

typedef enum {
    SERPENTINE_LAYOUT,
    PROGRESSIVE_LAYOUT
} matrix_layout_t;

static const matrix_layout_t MATRIX_LAYOUT = SERPENTINE_LAYOUT;

// Pixel art sprites (8x8 bitmaps with RGB colors)
typedef struct {
    const char* name;
    uint8_t data[8][8][3];  // [row][col][rgb]
} pixel_sprite_t;

// Define color palette for easier sprite creation
#define BLACK   {0, 0, 0}
#define WHITE   {255, 255, 255}
#define RED     {255, 0, 0}
#define GREEN   {0, 255, 0}
#define BLUE    {0, 0, 255}
#define YELLOW  {255, 255, 0}
#define CYAN    {0, 255, 255}
#define MAGENTA {255, 0, 255}
#define ORANGE  {255, 128, 0}
#define PINK    {255, 192, 203}
#define BROWN   {139, 69, 19}
#define GRAY    {128, 128, 128}

// Smiley face
static const uint8_t smiley_data[8][8][3] = {
    {BLACK, YELLOW, YELLOW, YELLOW, YELLOW, YELLOW, YELLOW, BLACK},
    {YELLOW, YELLOW, YELLOW, YELLOW, YELLOW, YELLOW, YELLOW, YELLOW},
    {YELLOW, BLACK, YELLOW, YELLOW, YELLOW, YELLOW, BLACK, YELLOW},
    {YELLOW, YELLOW, YELLOW, YELLOW, YELLOW, YELLOW, YELLOW, YELLOW},
    {YELLOW, BLACK, YELLOW, YELLOW, YELLOW, YELLOW, BLACK, YELLOW},
    {YELLOW, YELLOW, BLACK, BLACK, BLACK, BLACK, YELLOW, YELLOW},
    {YELLOW, YELLOW, YELLOW, YELLOW, YELLOW, YELLOW, YELLOW, YELLOW},
    {BLACK, YELLOW, YELLOW, YELLOW, YELLOW, YELLOW, YELLOW, BLACK}
};

// Heart
static const uint8_t heart_data[8][8][3] = {
    {BLACK, BLACK, BLACK, BLACK, BLACK, BLACK, BLACK, BLACK},
    {BLACK, RED, RED, BLACK, BLACK, RED, RED, BLACK},
    {RED, RED, RED, RED, RED, RED, RED, RED},
    {RED, RED, RED, RED, RED, RED, RED, RED},
    {BLACK, RED, RED, RED, RED, RED, RED, BLACK},
    {BLACK, BLACK, RED, RED, RED, RED, BLACK, BLACK},
    {BLACK, BLACK, BLACK, RED, RED, BLACK, BLACK, BLACK},
    {BLACK, BLACK, BLACK, BLACK, BLACK, BLACK, BLACK, BLACK}
};

// Ghost (Pac-Man style)
static const uint8_t ghost_data[8][8][3] = {
    {BLACK, BLACK, CYAN, CYAN, CYAN, CYAN, BLACK, BLACK},
    {BLACK, CYAN, CYAN, CYAN, CYAN, CYAN, CYAN, BLACK},
    {CYAN, CYAN, WHITE, BLACK, CYAN, WHITE, BLACK, CYAN},
    {CYAN, CYAN, WHITE, WHITE, CYAN, WHITE, WHITE, CYAN},
    {CYAN, CYAN, CYAN, CYAN, CYAN, CYAN, CYAN, CYAN},
    {CYAN, CYAN, CYAN, CYAN, CYAN, CYAN, CYAN, CYAN},
    {CYAN, CYAN, CYAN, CYAN, CYAN, CYAN, CYAN, CYAN},
    {CYAN, BLACK, CYAN, BLACK, CYAN, BLACK, CYAN, BLACK}
};

// Mushroom (Mario style)
static const uint8_t mushroom_data[8][8][3] = {
    {BLACK, BLACK, RED, RED, RED, RED, BLACK, BLACK},
    {BLACK, RED, RED, RED, RED, RED, RED, BLACK},
    {RED, RED, WHITE, RED, RED, WHITE, RED, RED},
    {RED, RED, RED, RED, RED, RED, RED, RED},
    {BLACK, BLACK, WHITE, WHITE, WHITE, WHITE, BLACK, BLACK},
    {BLACK, WHITE, WHITE, WHITE, WHITE, WHITE, WHITE, BLACK},
    {BLACK, WHITE, WHITE, WHITE, WHITE, WHITE, WHITE, BLACK},
    {BLACK, BLACK, WHITE, WHITE, WHITE, WHITE, BLACK, BLACK}
};

// Star
static const uint8_t star_data[8][8][3] = {
    {BLACK, BLACK, BLACK, YELLOW, YELLOW, BLACK, BLACK, BLACK},
    {BLACK, BLACK, BLACK, YELLOW, YELLOW, BLACK, BLACK, BLACK},
    {BLACK, YELLOW, YELLOW, YELLOW, YELLOW, YELLOW, YELLOW, BLACK},
    {YELLOW, YELLOW, YELLOW, YELLOW, YELLOW, YELLOW, YELLOW, YELLOW},
    {BLACK, YELLOW, YELLOW, YELLOW, YELLOW, YELLOW, YELLOW, BLACK},
    {BLACK, BLACK, YELLOW, YELLOW, YELLOW, YELLOW, BLACK, BLACK},
    {BLACK, YELLOW, YELLOW, BLACK, BLACK, YELLOW, YELLOW, BLACK},
    {YELLOW, YELLOW, BLACK, BLACK, BLACK, BLACK, YELLOW, YELLOW}
};

// Invader (Space Invaders style)
static const uint8_t invader_data[8][8][3] = {
    {BLACK, BLACK, GREEN, BLACK, BLACK, GREEN, BLACK, BLACK},
    {BLACK, BLACK, BLACK, GREEN, GREEN, BLACK, BLACK, BLACK},
    {BLACK, BLACK, GREEN, GREEN, GREEN, GREEN, BLACK, BLACK},
    {BLACK, GREEN, GREEN, BLACK, BLACK, GREEN, GREEN, BLACK},
    {GREEN, GREEN, GREEN, GREEN, GREEN, GREEN, GREEN, GREEN},
    {GREEN, BLACK, GREEN, GREEN, GREEN, GREEN, BLACK, GREEN},
    {GREEN, BLACK, GREEN, BLACK, BLACK, GREEN, BLACK, GREEN},
    {BLACK, BLACK, GREEN, BLACK, BLACK, GREEN, BLACK, BLACK}
};

// Array of all sprites
static const pixel_sprite_t pixel_sprites[] = {
    {"smiley", {{{0}}}},
    {"heart", {{{0}}}},
    {"ghost", {{{0}}}},
    {"mushroom", {{{0}}}},
    {"star", {{{0}}}},
    {"invader", {{{0}}}}
};

static const int SPRITE_COUNT = 6;

// Animation state variables (after type definitions)
static volatile animation_type_t matrix1_current_animation = ANIMATION_BLUE_TO_RED;
static volatile animation_type_t matrix2_current_animation = ANIMATION_GREEN_TO_YELLOW;
static volatile sync_animation_type_t current_sync_animation = SYNC_BOUNCING_BALL;

static inline uint8_t lerp_uint8(uint8_t a, uint8_t b, float t) {
    return (uint8_t)(a + (b - a) * t);
}

static rgb_t lerp_color(rgb_t from, rgb_t to, float t) {
    rgb_t result;
    result.r = lerp_uint8(from.r, to.r, t);
    result.g = lerp_uint8(from.g, to.g, t);
    result.b = lerp_uint8(from.b, to.b, t);
    return result;
}

static float ease_in_out_cubic(float t) {
    if (t < 0.5) {
        return 4 * t * t * t;
    } else {
        return 1 - pow(-2 * t + 2, 3) / 2;
    }
}

static int xy_to_index(int x, int y) {
    if (x < 0 || x >= MATRIX_WIDTH || y < 0 || y >= MATRIX_HEIGHT) {
        return -1;
    }

    if (MATRIX_LAYOUT == SERPENTINE_LAYOUT) {
        if (y % 2 == 0) {
            return y * MATRIX_WIDTH + x;
        } else {
            return y * MATRIX_WIDTH + (MATRIX_WIDTH - 1 - x);
        }
    } else {
        return y * MATRIX_WIDTH + x;
    }
}

static void set_pixel(uint8_t *pixels, int x, int y, rgb_t color) {
    int index = xy_to_index(x, y);
    if (index >= 0) {
        pixels[index * 3 + 0] = color.g;
        pixels[index * 3 + 1] = color.r;
        pixels[index * 3 + 2] = color.b;
    }
}


static void draw_line(uint8_t *pixels, int x0, int y0, int x1, int y1, rgb_t color) {
    int dx = abs(x1 - x0);
    int dy = abs(y1 - y0);
    int sx = (x0 < x1) ? 1 : -1;
    int sy = (y0 < y1) ? 1 : -1;
    int err = dx - dy;

    while (1) {
        set_pixel(pixels, x0, y0, color);

        if (x0 == x1 && y0 == y1) break;

        int e2 = 2 * err;
        if (e2 > -dy) {
            err -= dy;
            x0 += sx;
        }
        if (e2 < dx) {
            err += dx;
            y0 += sy;
        }
    }
}

static void draw_rect(uint8_t *pixels, int x, int y, int w, int h, rgb_t color, bool filled) {
    if (filled) {
        for (int i = y; i < y + h && i < MATRIX_HEIGHT; i++) {
            for (int j = x; j < x + w && j < MATRIX_WIDTH; j++) {
                set_pixel(pixels, j, i, color);
            }
        }
    } else {
        draw_line(pixels, x, y, x + w - 1, y, color);
        draw_line(pixels, x + w - 1, y, x + w - 1, y + h - 1, color);
        draw_line(pixels, x + w - 1, y + h - 1, x, y + h - 1, color);
        draw_line(pixels, x, y + h - 1, x, y, color);
    }
}

static void draw_sprite(uint8_t *pixels, const uint8_t sprite[8][8][3], int offset_x, int offset_y) {
    for (int y = 0; y < 8; y++) {
        for (int x = 0; x < 8; x++) {
            rgb_t color = {sprite[y][x][0], sprite[y][x][1], sprite[y][x][2]};
            if (color.r != 0 || color.g != 0 || color.b != 0) {  // Skip black pixels
                set_pixel(pixels, x + offset_x, y + offset_y, color);
            }
        }
    }
}

static void init_sprites(void) {
    // Copy sprite data to the array (workaround for initialization)
    memcpy((void*)pixel_sprites[0].data, smiley_data, sizeof(smiley_data));
    memcpy((void*)pixel_sprites[1].data, heart_data, sizeof(heart_data));
    memcpy((void*)pixel_sprites[2].data, ghost_data, sizeof(ghost_data));
    memcpy((void*)pixel_sprites[3].data, mushroom_data, sizeof(mushroom_data));
    memcpy((void*)pixel_sprites[4].data, star_data, sizeof(star_data));
    memcpy((void*)pixel_sprites[5].data, invader_data, sizeof(invader_data));
}

static void configure_ldr(void) {
    adc_oneshot_unit_init_cfg_t init_config1 = {
        .unit_id = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_config1, &adc1_handle));

    adc_oneshot_chan_cfg_t config = {
        .bitwidth = ADC_BITWIDTH_12,
        .atten = ADC_ATTEN_DB_12,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1_handle, LDR_ADC_CHANNEL, &config));
    ESP_LOGI(TAG, "LDR configured on GPIO3");
}

static void configure_led_matrices(void) {
    int gpio_pins[NUM_MATRICES] = {MATRIX1_GPIO_NUM, MATRIX2_GPIO_NUM};

    for (int i = 0; i < NUM_MATRICES; i++) {
        rmt_tx_channel_config_t tx_chan_config = {
            .clk_src = RMT_CLK_SRC_DEFAULT,
            .gpio_num = gpio_pins[i],
            .mem_block_symbols = 64,
            .resolution_hz = LED_STRIP_RMT_RES_HZ,
            .trans_queue_depth = 4,
        };
        ESP_ERROR_CHECK(rmt_new_tx_channel(&tx_chan_config, &led_chan[i]));

        led_strip_encoder_config_t encoder_config = {
            .resolution = LED_STRIP_RMT_RES_HZ,
        };
        ESP_ERROR_CHECK(rmt_new_led_strip_encoder(&encoder_config, &led_encoder[i]));
        ESP_ERROR_CHECK(rmt_enable(led_chan[i]));
        ESP_LOGI(TAG, "LED matrix %d configured on GPIO%d", i + 1, gpio_pins[i]);
    }
}

static void update_matrix(int matrix_index, uint8_t *pixels) {
    if (matrix_index < 0 || matrix_index >= NUM_MATRICES) return;

    rmt_transmit_config_t tx_config = {
        .loop_count = 0,
    };
    ESP_ERROR_CHECK(rmt_transmit(led_chan[matrix_index], led_encoder[matrix_index],
                  pixels, MATRIX_LED_COUNT * 3, &tx_config));
    ESP_ERROR_CHECK(rmt_tx_wait_all_done(led_chan[matrix_index], portMAX_DELAY));
}


static void set_all_leds(uint8_t *pixels, rgb_t color) {
    for (int i = 0; i < MATRIX_LED_COUNT; i++) {
        pixels[i * 3 + 0] = color.g;
        pixels[i * 3 + 1] = color.r;
        pixels[i * 3 + 2] = color.b;
    }
}

static void clear_matrix(uint8_t *pixels) {
    memset(pixels, 0, MATRIX_LED_COUNT * 3);
}

static void animation_blue_to_red(uint8_t *pixels, float progress) {
    rgb_t blue = {0, 0, 255};
    rgb_t red = {255, 0, 0};
    rgb_t black = {0, 0, 0};

    rgb_t current_color;
    float fade_progress;

    if (progress < 0.2f) {
        fade_progress = progress / 0.2f;
        current_color = lerp_color(black, blue, ease_in_out_cubic(fade_progress));
    } else if (progress < 0.8f) {
        fade_progress = (progress - 0.2f) / 0.6f;
        current_color = lerp_color(blue, red, fade_progress);
    } else {
        fade_progress = (progress - 0.8f) / 0.2f;
        current_color = lerp_color(red, black, ease_in_out_cubic(fade_progress));
    }

    set_all_leds(pixels, current_color);
}

static void animation_green_to_yellow(uint8_t *pixels, float progress) {
    rgb_t green = {0, 255, 0};
    rgb_t yellow = {255, 255, 0};
    rgb_t black = {0, 0, 0};

    rgb_t current_color;
    float fade_progress;

    if (progress < 0.2f) {
        fade_progress = progress / 0.2f;
        current_color = lerp_color(black, green, ease_in_out_cubic(fade_progress));
    } else if (progress < 0.8f) {
        fade_progress = (progress - 0.2f) / 0.6f;
        current_color = lerp_color(green, yellow, fade_progress);
    } else {
        fade_progress = (progress - 0.8f) / 0.2f;
        current_color = lerp_color(yellow, black, ease_in_out_cubic(fade_progress));
    }

    set_all_leds(pixels, current_color);
}

static void animation_two_color_switch(uint8_t *pixels, float progress) {
    rgb_t color1 = {255, 0, 128};
    rgb_t color2 = {0, 128, 255};
    rgb_t black = {0, 0, 0};

    rgb_t first_color, second_color;
    float fade_progress;

    if (progress < 0.1f) {
        fade_progress = progress / 0.1f;
        first_color = lerp_color(black, color1, ease_in_out_cubic(fade_progress));
        second_color = lerp_color(black, color2, ease_in_out_cubic(fade_progress));
    } else if (progress < 0.9f) {
        fade_progress = (progress - 0.1f) / 0.8f;
        first_color = lerp_color(color1, color2, fade_progress);
        second_color = lerp_color(color2, color1, fade_progress);
    } else {
        fade_progress = (progress - 0.9f) / 0.1f;
        first_color = lerp_color(color2, black, ease_in_out_cubic(fade_progress));
        second_color = lerp_color(color1, black, ease_in_out_cubic(fade_progress));
    }

    for (int y = 0; y < MATRIX_HEIGHT; y++) {
        for (int x = 0; x < MATRIX_WIDTH; x++) {
            if ((x + y) % 2 == 0) {
                set_pixel(pixels, x, y, first_color);
            } else {
                set_pixel(pixels, x, y, second_color);
            }
        }
    }
}

static void animation_random_colors(uint8_t *pixels, float progress) {
    static uint32_t last_change = 0;
    uint32_t current_time = xTaskGetTickCount();

    if (current_time - last_change > pdMS_TO_TICKS(200)) {
        rgb_t pure_colors[3] = {
            {255, 0, 0},   // Pure Red
            {0, 255, 0},   // Pure Green
            {0, 0, 255}    // Pure Blue
        };

        for (int y = 0; y < MATRIX_HEIGHT; y++) {
            for (int x = 0; x < MATRIX_WIDTH; x++) {
                int color_index = esp_random() % 3;
                rgb_t selected_color = pure_colors[color_index];

                uint8_t brightness = (progress < 0.1f) ? (255 * progress / 0.1f) :
                                    (progress > 0.9f) ? (255 * (1.0f - progress) / 0.1f) : 255;

                rgb_t dimmed = {
                    selected_color.r * brightness / 255,
                    selected_color.g * brightness / 255,
                    selected_color.b * brightness / 255
                };
                set_pixel(pixels, x, y, dimmed);
            }
        }
        last_change = current_time;
    }
}

static void animation_scrolling_text(uint8_t *pixels, float progress) {
    clear_matrix(pixels);

    rgb_t color = {0, 255, 128};
    int offset = (int)(progress * (MATRIX_WIDTH + 3)) - 3;

    // Simple pattern that scrolls across
    for (int y = 2; y < 6; y++) {
        for (int x = 0; x < 3; x++) {
            int pos_x = x + offset;
            if (pos_x >= 0 && pos_x < MATRIX_WIDTH) {
                set_pixel(pixels, pos_x, y, color);
            }
        }
    }
}

static void animation_spiral(uint8_t *pixels, float progress) {
    clear_matrix(pixels);

    rgb_t color = {128, 0, 255};
    float fade_progress;

    if (progress < 0.1f) {
        fade_progress = progress / 0.1f;
        color.r = color.r * ease_in_out_cubic(fade_progress);
        color.g = color.g * ease_in_out_cubic(fade_progress);
        color.b = color.b * ease_in_out_cubic(fade_progress);
    } else if (progress > 0.9f) {
        fade_progress = (1.0f - progress) / 0.1f;
        color.r = color.r * ease_in_out_cubic(fade_progress);
        color.g = color.g * ease_in_out_cubic(fade_progress);
        color.b = color.b * ease_in_out_cubic(fade_progress);
    }

    // Draw expanding/contracting rectangles
    int max_rect = 4;
    float rect_progress = (progress < 0.5f) ? (progress * 2) : (2 - progress * 2);
    int num_rects = (int)(rect_progress * max_rect);

    for (int i = 0; i <= num_rects; i++) {
        int x = i;
        int y = i;
        int w = MATRIX_WIDTH - (i * 2);
        int h = MATRIX_HEIGHT - (i * 2);

        if (w > 0 && h > 0) {
            rgb_t rect_color = {
                color.r * (max_rect - i) / max_rect,
                color.g * (max_rect - i) / max_rect,
                color.b * (max_rect - i) / max_rect
            };
            draw_rect(pixels, x, y, w, h, rect_color, false);
        }
    }
}

static void animation_pixel_art(uint8_t *pixels, float progress) {
    clear_matrix(pixels);

    // Each sprite gets equal time during the animation
    float sprite_duration = 1.0f / SPRITE_COUNT;
    int current_sprite_index = (int)(progress / sprite_duration);

    // Handle edge case at end of animation
    if (current_sprite_index >= SPRITE_COUNT) {
        current_sprite_index = SPRITE_COUNT - 1;
    }

    float sprite_progress = (progress - (current_sprite_index * sprite_duration)) / sprite_duration;

    // Add fade in/out effect for each sprite
    float brightness = 1.0f;
    if (sprite_progress < 0.15f) {
        // Fade in
        brightness = ease_in_out_cubic(sprite_progress / 0.15f);
    } else if (sprite_progress > 0.85f) {
        // Fade out
        brightness = ease_in_out_cubic((1.0f - sprite_progress) / 0.15f);
    }

    // Draw the current sprite with brightness adjustment
    for (int y = 0; y < 8; y++) {
        for (int x = 0; x < 8; x++) {
            rgb_t color = {
                pixel_sprites[current_sprite_index].data[y][x][0] * brightness,
                pixel_sprites[current_sprite_index].data[y][x][1] * brightness,
                pixel_sprites[current_sprite_index].data[y][x][2] * brightness
            };

            // Don't draw pure black pixels (transparent)
            if (pixel_sprites[current_sprite_index].data[y][x][0] != 0 ||
                pixel_sprites[current_sprite_index].data[y][x][1] != 0 ||
                pixel_sprites[current_sprite_index].data[y][x][2] != 0) {
                set_pixel(pixels, x, y, color);
            }
        }
    }

    ESP_LOGI(TAG, "Pixel art: sprite %d/%d, progress %.2f, brightness %.2f",
             current_sprite_index + 1, SPRITE_COUNT, sprite_progress, brightness);
}

static void animation_pixel_art_offset(uint8_t *pixels, float progress, int offset) {
    clear_matrix(pixels);

    // Each sprite gets equal time during the animation
    float sprite_duration = 1.0f / SPRITE_COUNT;
    int current_sprite_index = (int)(progress / sprite_duration);

    // Apply offset and wrap around
    current_sprite_index = (current_sprite_index + offset) % SPRITE_COUNT;

    float sprite_progress = (progress - ((int)(progress / sprite_duration) * sprite_duration)) / sprite_duration;

    // Add fade in/out effect for each sprite
    float brightness = 1.0f;
    if (sprite_progress < 0.15f) {
        brightness = ease_in_out_cubic(sprite_progress / 0.15f);
    } else if (sprite_progress > 0.85f) {
        brightness = ease_in_out_cubic((1.0f - sprite_progress) / 0.15f);
    }

    // Use the draw_sprite function to avoid unused function warning
    uint8_t temp_sprite[8][8][3];
    memcpy(temp_sprite, pixel_sprites[current_sprite_index].data, sizeof(temp_sprite));

    // Apply brightness adjustment
    for (int y = 0; y < 8; y++) {
        for (int x = 0; x < 8; x++) {
            temp_sprite[y][x][0] = temp_sprite[y][x][0] * brightness;
            temp_sprite[y][x][1] = temp_sprite[y][x][1] * brightness;
            temp_sprite[y][x][2] = temp_sprite[y][x][2] * brightness;
        }
    }

    draw_sprite(pixels, temp_sprite, 0, 0);
}

// Synchronized animation functions
static void sync_bouncing_ball(uint8_t *matrix1_pixels, uint8_t *matrix2_pixels, float progress) {
    clear_matrix(matrix1_pixels);
    clear_matrix(matrix2_pixels);

    rgb_t ball_color = {255, 128, 0};  // Orange ball
    int ball_size = 2;

    // Ball bounces back and forth between matrices
    float bounce_progress = progress * 4.0f;  // 4 bounces during animation
    int cycle = (int)bounce_progress;
    float cycle_progress = bounce_progress - cycle;

    bool on_matrix1 = (cycle % 2 == 0);

    if (on_matrix1) {
        // Ball moving on matrix 1
        int x = (int)(cycle_progress * (MATRIX_WIDTH - ball_size));
        int y = 3;  // Middle height
        draw_rect(matrix1_pixels, x, y, ball_size, ball_size, ball_color, true);
    } else {
        // Ball moving on matrix 2
        int x = (int)((1.0f - cycle_progress) * (MATRIX_WIDTH - ball_size));
        int y = 3;
        draw_rect(matrix2_pixels, x, y, ball_size, ball_size, ball_color, true);
    }
}

static void sync_wave_propagation(uint8_t *matrix1_pixels, uint8_t *matrix2_pixels, float progress) {
    clear_matrix(matrix1_pixels);
    clear_matrix(matrix2_pixels);

    rgb_t wave_color = {0, 255, 255};  // Cyan wave

    // Wave starts from matrix 1 and propagates to matrix 2
    float wave_position = progress * (MATRIX_WIDTH * 2 + 4);  // Extra space for transition

    for (int x = 0; x < MATRIX_WIDTH; x++) {
        for (int y = 0; y < MATRIX_HEIGHT; y++) {
            // Calculate distance from wave front
            float distance1 = fabsf(x - wave_position);
            float distance2 = fabsf(x - (wave_position - MATRIX_WIDTH - 2));

            // Wave effect on matrix 1
            if (distance1 < 2.0f && wave_position >= 0) {
                float intensity = 1.0f - (distance1 / 2.0f);
                rgb_t color = {
                    wave_color.r * intensity,
                    wave_color.g * intensity,
                    wave_color.b * intensity
                };
                set_pixel(matrix1_pixels, x, y, color);
            }

            // Wave effect on matrix 2
            if (distance2 < 2.0f && wave_position >= MATRIX_WIDTH + 2) {
                float intensity = 1.0f - (distance2 / 2.0f);
                rgb_t color = {
                    wave_color.r * intensity,
                    wave_color.g * intensity,
                    wave_color.b * intensity
                };
                set_pixel(matrix2_pixels, x, y, color);
            }
        }
    }
}

static void sync_lightning_bolt(uint8_t *matrix1_pixels, uint8_t *matrix2_pixels, float progress) {
    clear_matrix(matrix1_pixels);
    clear_matrix(matrix2_pixels);

    rgb_t lightning_color = {255, 255, 128};  // Bright yellow

    // Lightning flashes randomly with decreasing intensity
    if (progress < 0.1f || (progress > 0.3f && progress < 0.35f) || (progress > 0.6f && progress < 0.62f)) {
        // Flash both matrices simultaneously
        float intensity = 1.0f;
        if (progress > 0.3f) intensity = 0.6f;
        if (progress > 0.6f) intensity = 0.3f;

        rgb_t flash_color = {
            lightning_color.r * intensity,
            lightning_color.g * intensity,
            lightning_color.b * intensity
        };

        // Random lightning pattern
        for (int y = 0; y < MATRIX_HEIGHT; y++) {
            if (esp_random() % 3 == 0) {  // 33% chance per row
                int x = esp_random() % MATRIX_WIDTH;
                set_pixel(matrix1_pixels, x, y, flash_color);
                set_pixel(matrix2_pixels, x, y, flash_color);
            }
        }
    }
}

static void sync_expanding_circle(uint8_t *matrix1_pixels, uint8_t *matrix2_pixels, float progress) {
    clear_matrix(matrix1_pixels);
    clear_matrix(matrix2_pixels);

    rgb_t circle_color = {255, 0, 255};  // Magenta

    // Circle expands from center of matrix 1, reaches matrix 2
    float radius = progress * 12.0f;  // Expand beyond single matrix
    int center_x = MATRIX_WIDTH / 2;
    int center_y = MATRIX_HEIGHT / 2;

    for (int x = 0; x < MATRIX_WIDTH; x++) {
        for (int y = 0; y < MATRIX_HEIGHT; y++) {
            // Distance from center of matrix 1
            float distance1 = sqrtf((x - center_x) * (x - center_x) + (y - center_y) * (y - center_y));
            // Distance from center assuming matrix 2 is offset
            float distance2 = sqrtf((x - center_x) * (x - center_x) + (y - center_y) * (y - center_y)) + 8;

            // Draw ring on matrix 1
            if (fabsf(distance1 - radius) < 1.0f && radius > 0) {
                set_pixel(matrix1_pixels, x, y, circle_color);
            }

            // Draw ring on matrix 2 when circle reaches it
            if (fabsf(distance2 - radius) < 1.0f && radius > 8) {
                set_pixel(matrix2_pixels, x, y, circle_color);
            }
        }
    }
}

static void sync_data_transfer(uint8_t *matrix1_pixels, uint8_t *matrix2_pixels, float progress) {
    clear_matrix(matrix1_pixels);
    clear_matrix(matrix2_pixels);

    rgb_t data_color = {0, 255, 0};  // Green data packets

    // Simulate data packets moving from matrix 1 to matrix 2
    int num_packets = 3;

    for (int packet = 0; packet < num_packets; packet++) {
        float packet_progress = progress * 2.0f - (packet * 0.3f);  // Staggered packets

        if (packet_progress >= 0.0f && packet_progress <= 1.0f) {
            if (packet_progress < 0.4f) {
                // Packet on matrix 1, moving right
                int x = (int)(packet_progress / 0.4f * MATRIX_WIDTH);
                if (x < MATRIX_WIDTH) {
                    set_pixel(matrix1_pixels, x, 2 + packet, data_color);
                    set_pixel(matrix1_pixels, x, 3 + packet, data_color);
                }
            } else if (packet_progress > 0.6f) {
                // Packet on matrix 2, moving right
                int x = (int)((packet_progress - 0.6f) / 0.4f * MATRIX_WIDTH);
                if (x < MATRIX_WIDTH) {
                    set_pixel(matrix2_pixels, x, 2 + packet, data_color);
                    set_pixel(matrix2_pixels, x, 3 + packet, data_color);
                }
            }
        }
    }
}

static void sync_pendulum(uint8_t *matrix1_pixels, uint8_t *matrix2_pixels, float progress) {
    clear_matrix(matrix1_pixels);
    clear_matrix(matrix2_pixels);

    rgb_t pendulum_color = {255, 255, 255};  // White pendulum

    // Pendulum swings between matrices
    float swing_angle = sinf(progress * M_PI * 4) * 0.7f;  // Multiple swings

    if (swing_angle < 0) {
        // Pendulum on matrix 1
        int x = MATRIX_WIDTH / 2 + (int)(swing_angle * MATRIX_WIDTH / 2);
        int y = MATRIX_HEIGHT - 1 - (int)(fabsf(swing_angle) * 3);  // Higher when swinging

        if (x >= 0 && x < MATRIX_WIDTH && y >= 0) {
            // Draw pendulum bob
            set_pixel(matrix1_pixels, x, y, pendulum_color);
            // Draw string
            for (int i = 0; i < y; i++) {
                set_pixel(matrix1_pixels, MATRIX_WIDTH / 2, i, (rgb_t){64, 64, 64});
            }
        }
    } else {
        // Pendulum on matrix 2
        int x = MATRIX_WIDTH / 2 - (int)(swing_angle * MATRIX_WIDTH / 2);
        int y = MATRIX_HEIGHT - 1 - (int)(swing_angle * 3);

        if (x >= 0 && x < MATRIX_WIDTH && y >= 0) {
            // Draw pendulum bob
            set_pixel(matrix2_pixels, x, y, pendulum_color);
            // Draw string
            for (int i = 0; i < y; i++) {
                set_pixel(matrix2_pixels, MATRIX_WIDTH / 2, i, (rgb_t){64, 64, 64});
            }
        }
    }
}

static void run_sync_animation(sync_animation_type_t sync_type, uint8_t *matrix1_pixels, uint8_t *matrix2_pixels, float progress) {
    switch (sync_type) {
        case SYNC_BOUNCING_BALL:
            sync_bouncing_ball(matrix1_pixels, matrix2_pixels, progress);
            break;
        case SYNC_WAVE_PROPAGATION:
            sync_wave_propagation(matrix1_pixels, matrix2_pixels, progress);
            break;
        case SYNC_LIGHTNING_BOLT:
            sync_lightning_bolt(matrix1_pixels, matrix2_pixels, progress);
            break;
        case SYNC_EXPANDING_CIRCLE:
            sync_expanding_circle(matrix1_pixels, matrix2_pixels, progress);
            break;
        case SYNC_DATA_TRANSFER:
            sync_data_transfer(matrix1_pixels, matrix2_pixels, progress);
            break;
        case SYNC_PENDULUM:
            sync_pendulum(matrix1_pixels, matrix2_pixels, progress);
            break;
        default:
            break;
    }
}

static void ldr_monitor_task(void *pvParameter) {
    int readings[10] = {0};
    int reading_index = 0;
    bool buffer_filled = false;
    int frame_delay_ms = 1000 / ANIMATION_FPS; // 20ms at 50 FPS

    while (1) {
        int ldr_value = 0;
        ESP_ERROR_CHECK(adc_oneshot_read(adc1_handle, LDR_ADC_CHANNEL, &ldr_value));

        // Store reading in circular buffer
        readings[reading_index] = ldr_value;
        reading_index = (reading_index + 1) % 10;

        // Mark buffer as filled after first 10 readings
        if (reading_index == 0) {
            buffer_filled = true;
        }

        // Only check threshold after buffer is filled
        if (buffer_filled && !force_next_animation) {
            // Calculate average of 10 readings
            int sum = 0;
            for (int i = 0; i < 10; i++) {
                sum += readings[i];
            }
            int average = sum / 10;

            if (average < LDR_THRESHOLD) {
                ESP_LOGI(TAG, "LDR triggered: avg=%d (threshold: %d)", average, LDR_THRESHOLD);
                force_next_animation = true;
            }
        }

        vTaskDelay(pdMS_TO_TICKS(frame_delay_ms));
    }
}

static void run_single_animation(animation_type_t animation_type, uint8_t *pixels, float progress) {
    switch (animation_type) {
        case ANIMATION_BLUE_TO_RED:
            animation_blue_to_red(pixels, progress);
            break;
        case ANIMATION_GREEN_TO_YELLOW:
            animation_green_to_yellow(pixels, progress);
            break;
        case ANIMATION_TWO_COLOR_SWITCH:
            animation_two_color_switch(pixels, progress);
            break;
        case ANIMATION_RANDOM_COLORS:
            animation_random_colors(pixels, progress);
            break;
        case ANIMATION_SCROLLING_TEXT:
            animation_scrolling_text(pixels, progress);
            break;
        case ANIMATION_SPIRAL:
            animation_spiral(pixels, progress);
            break;
        case ANIMATION_PIXEL_ART:
            animation_pixel_art(pixels, progress);
            break;
        default:
            break;
    }
}

static animation_type_t get_random_animation(void) {
    return (animation_type_t)(esp_random() % ANIMATION_COUNT);
}

static void matrix_task(void *pvParameter) {
    int matrix_id = *((int*)pvParameter);
    uint8_t matrix_pixels[MATRIX_LED_COUNT * 3];
    uint8_t sync_matrix1_pixels[MATRIX_LED_COUNT * 3];
    uint8_t sync_matrix2_pixels[MATRIX_LED_COUNT * 3];

    ESP_LOGI(TAG, "Matrix %d task started on core %d", matrix_id + 1, xPortGetCoreID());

    while (1) {
        // Wait for animation to start
        if (xSemaphoreTake(animation_sync_semaphore, portMAX_DELAY)) {

            if (sync_animation_running) {
                // Handle synchronized animation
                if (matrix_id == 0) {  // Only matrix 1 task runs sync animation
                    ESP_LOGI(TAG, "Running synchronized animation %d", current_sync_animation);

                    int frame_delay_ms = 1000 / ANIMATION_FPS;
                    int total_frames = SYNC_ANIMATION_DURATION_MS / frame_delay_ms;

                    for (int frame = 0; frame < total_frames && sync_animation_running; frame++) {
                        float progress = (float)frame / total_frames;

                        run_sync_animation(current_sync_animation, sync_matrix1_pixels, sync_matrix2_pixels, progress);

                        update_matrix(0, sync_matrix1_pixels);
                        update_matrix(1, sync_matrix2_pixels);

                        vTaskDelay(pdMS_TO_TICKS(frame_delay_ms));

                        if (force_next_animation && frame > total_frames / 4) {
                            ESP_LOGI(TAG, "Sync animation interrupted by LDR trigger");
                            break;
                        }
                    }

                    // Clear both matrices
                    clear_matrix(sync_matrix1_pixels);
                    clear_matrix(sync_matrix2_pixels);
                    update_matrix(0, sync_matrix1_pixels);
                    update_matrix(1, sync_matrix2_pixels);
                }
                // Matrix 2 task just waits during sync animation

            } else {
                // Handle individual animation
                animation_type_t current_animation = (matrix_id == 0) ? matrix1_current_animation : matrix2_current_animation;

                ESP_LOGI(TAG, "Matrix %d running animation %d", matrix_id + 1, current_animation);

                int frame_delay_ms = 1000 / ANIMATION_FPS;
                int total_frames = ANIMATION_DURATION_MS / frame_delay_ms;

                for (int frame = 0; frame < total_frames && animation_running; frame++) {
                    float progress = (float)frame / total_frames;

                    run_single_animation(current_animation, matrix_pixels, progress);
                    update_matrix(matrix_id, matrix_pixels);

                    vTaskDelay(pdMS_TO_TICKS(frame_delay_ms));

                    if (force_next_animation && frame > total_frames / 4) {
                        ESP_LOGI(TAG, "Matrix %d animation interrupted by LDR trigger", matrix_id + 1);
                        break;
                    }
                }

                // Clear matrix when animation ends
                clear_matrix(matrix_pixels);
                update_matrix(matrix_id, matrix_pixels);
            }
        }
    }
}

static sync_animation_type_t get_random_sync_animation(void) {
    return (sync_animation_type_t)(esp_random() % SYNC_COUNT);
}

static bool should_trigger_sync_animation(void) {
    return (esp_random() % SYNC_ANIMATION_PROBABILITY) == 0;
}

static void start_sync_animation(void) {
    current_sync_animation = get_random_sync_animation();
    sync_animation_running = true;
    animation_running = false;

    ESP_LOGI(TAG, "🎯 Starting synchronized animation: %d", current_sync_animation);

    // Release matrix tasks to start sync animation
    xSemaphoreGive(animation_sync_semaphore);
    xSemaphoreGive(animation_sync_semaphore);
}

static void start_individual_animations(void) {
    // Select random animations for each matrix
    animation_type_t new_matrix1_animation = get_random_animation();
    animation_type_t new_matrix2_animation = get_random_animation();

    // Ensure different animations on each matrix
    while (new_matrix2_animation == new_matrix1_animation && ANIMATION_COUNT > 1) {
        new_matrix2_animation = get_random_animation();
    }

    ESP_LOGI(TAG, "Starting individual animations - Matrix 1: %d, Matrix 2: %d",
             new_matrix1_animation, new_matrix2_animation);

    // Update global animation variables
    matrix1_current_animation = new_matrix1_animation;
    matrix2_current_animation = new_matrix2_animation;
    animation_running = true;
    sync_animation_running = false;

    // Release both matrix tasks to start animations
    xSemaphoreGive(animation_sync_semaphore);
    xSemaphoreGive(animation_sync_semaphore);
}

void app_main(void) {
    ESP_LOGI(TAG, "Starting Dual-Core LED Matrix Animation System");

    init_sprites();
    configure_led_matrices();
    configure_ldr();

    // Create synchronization semaphore
    animation_sync_semaphore = xSemaphoreCreateCounting(2, 0);

    // Task parameters for matrix identification
    static int matrix1_id = 0;
    static int matrix2_id = 1;

    // Create matrix tasks on different cores
    xTaskCreatePinnedToCore(matrix_task, "matrix1_task", 4096, &matrix1_id, 6, NULL, 0);  // Core 0
    xTaskCreatePinnedToCore(matrix_task, "matrix2_task", 4096, &matrix2_id, 6, NULL, 1);  // Core 1

    // Create LDR monitor task on core 0 (with lower priority)
    xTaskCreatePinnedToCore(ldr_monitor_task, "ldr_monitor", 2048, NULL, 4, NULL, 0);

    ESP_LOGI(TAG, "System initialized. Starting dual-core animation loop.");
    ESP_LOGI(TAG, "Matrix 1 on GPIO%d (Core 0), Matrix 2 on GPIO%d (Core 1), LDR on GPIO3",
             MATRIX1_GPIO_NUM, MATRIX2_GPIO_NUM);

    while (1) {
        // Randomly decide between sync and individual animations
        if (should_trigger_sync_animation()) {
            start_sync_animation();
            // Wait for sync animation duration
            vTaskDelay(pdMS_TO_TICKS(SYNC_ANIMATION_DURATION_MS));
            sync_animation_running = false;
        } else {
            start_individual_animations();
            // Wait for individual animation duration
            vTaskDelay(pdMS_TO_TICKS(ANIMATION_DURATION_MS));
            animation_running = false;
        }

        if (!force_next_animation) {
            ESP_LOGI(TAG, "Waiting %d seconds before next animation",
                     WAIT_BETWEEN_ANIMATIONS_MS / 1000);

            for (int i = 0; i < WAIT_BETWEEN_ANIMATIONS_MS / 100; i++) {
                vTaskDelay(pdMS_TO_TICKS(100));
                if (force_next_animation) {
                    ESP_LOGI(TAG, "Wait interrupted by LDR trigger");
                    break;
                }
            }
        }

        force_next_animation = false;
    }
}