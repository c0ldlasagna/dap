#include "dap_library.h"

#include <stdbool.h>
#include <dirent.h>
#include <sys/stat.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>

#include "esp_log.h"

#define TAG "DAP_LIBRARY"

// ================= PRIVATE STATE =================

static char **s_tracks = NULL;
static size_t s_track_count = 0;
static size_t s_track_capacity = 0;

static size_t s_current_index = 0;

// ================= INTERNAL FUNCTIONS =================

static bool is_audio_file(const char *filename)
{
    const char *ext = strrchr(filename, '.');

    if (ext == NULL) {
        return false;
    }

    return (
        strcasecmp(ext, ".wav") == 0 ||
        strcasecmp(ext, ".mp3") == 0 ||
        strcasecmp(ext, ".flac") == 0||
        strcasecmp(ext, ".aac") ==0 ||
        strcasecmp(ext, ".m4a") ==0
    );
}

static void free_tracks(void)
{
    for (size_t i = 0; i < s_track_count; i++) {
        free(s_tracks[i]);
    }

    free(s_tracks);

    s_tracks = NULL;
    s_track_count = 0;
    s_track_capacity = 0;
    s_current_index = 0;
}

static esp_err_t append_track(const char *path)
{
    if (s_track_count == s_track_capacity) {
        size_t new_capacity =
            (s_track_capacity == 0) ? 16 : s_track_capacity * 2;

        char **new_tracks = realloc(
            s_tracks,
            new_capacity * sizeof(char *)
        );

        if (new_tracks == NULL) {
            return ESP_ERR_NO_MEM;
        }

        s_tracks = new_tracks;
        s_track_capacity = new_capacity;
    }

    char *new_path = malloc(strlen(path) + 1);

    if (new_path == NULL) {
        return ESP_ERR_NO_MEM;
    }

    strcpy(new_path, path);

    s_tracks[s_track_count++] = new_path;

    return ESP_OK;
}

static esp_err_t scan_directory(const char *path)
{
    DIR *dir = opendir(path);

    if (dir == NULL) {
        ESP_LOGE(TAG, "Failed to open directory: %s", path);
        return ESP_FAIL;
    }

    struct dirent *entry;
    esp_err_t ret = ESP_OK;

    while ((entry = readdir(dir)) != NULL) {

        if (strcmp(entry->d_name, ".") == 0 ||
            strcmp(entry->d_name, "..") == 0) {
            continue;
        }

        size_t path_length =
            strlen(path) + strlen(entry->d_name) + 2;

        char *full_path = malloc(path_length);

        if (full_path == NULL) {
            ret = ESP_ERR_NO_MEM;
            break;
        }

        int written = snprintf(
            full_path,
            path_length,
            "%s/%s",
            path,
            entry->d_name
        );

        if (written < 0 || (size_t)written >= path_length) {
            free(full_path);
            ret = ESP_FAIL;
            break;
        }

        struct stat st;

        if (stat(full_path, &st) != 0) {
            ESP_LOGW(TAG, "Cannot stat: %s", full_path);
            free(full_path);
            continue;
        }

        if (S_ISDIR(st.st_mode)) {

            ret = scan_directory(full_path);

        } else if (S_ISREG(st.st_mode) &&
                   is_audio_file(entry->d_name)) {

            ret = append_track(full_path);

            if (ret == ESP_OK) {
                ESP_LOGI(TAG, "Found: %s", full_path);
            }
        }

        free(full_path);

        if (ret != ESP_OK) {
            break;
        }
    }

    closedir(dir);

    return ret;
}

static int compare_tracks(const void *a, const void *b)
{
    const char *path_a = *(const char * const *)a;
    const char *path_b = *(const char * const *)b;

    return strcasecmp(path_a, path_b);
}

// ================= PUBLIC FUNCTIONS =================

esp_err_t dap_library_init(void)
{
    free_tracks();
    return ESP_OK;
}

esp_err_t dap_library_scan(const char *root)
{
    if (root == NULL || root[0] == '\0') {
        return ESP_ERR_INVALID_ARG;
    }

    free_tracks();

    esp_err_t ret = scan_directory(root);

    if (ret != ESP_OK) {
        free_tracks();
        return ret;
    }

    if (s_track_count > 1) {
        qsort(
            s_tracks,
            s_track_count,
            sizeof(char *),
            compare_tracks
        );
    }

    ESP_LOGI(
        TAG,
        "Found %u audio files",
        (unsigned int)s_track_count
    );

    return ESP_OK;
}

void dap_library_deinit(void)
{
    free_tracks();
}

size_t dap_library_get_count(void)
{
    return s_track_count;
}

const char *dap_library_get_track(size_t index)
{
    if (index >= s_track_count) {
        return NULL;
    }

    return s_tracks[index];
}

const char *dap_library_get_next(void)
{
    if (s_track_count == 0) {
        return NULL;
    }

    const char *track = s_tracks[s_current_index];

    s_current_index = (s_current_index + 1) % s_track_count;

    return track;
}

void dap_library_reset(void)
{
    s_current_index = 0;
}