#pragma once

#include <algorithm>
#include <cstddef>
#include <new>
#include <utility>


namespace straple {

/**
 * Двумерная матрица, владеющая непрерывным массивом T в порядке row-major:
 * индекс элемента (row, col) == row * cols + col.
 */
template<typename T>
class Matrix {
    T *data_{nullptr};
    std::size_t rows_{0};
    std::size_t cols_{0};

    static void destroy_n(T *p, std::size_t n) {
        if (p == nullptr || n == 0) {
            return;
        }
        for (std::size_t i = 0; i < n; ++i) {
            p[i].~T();
        }
    }

    static T *allocate_construct(std::size_t n) {
        if (n == 0) {
            return nullptr;
        }
        void *raw = ::operator new[](n * sizeof(T), std::align_val_t{alignof(T)});
        T *p = static_cast<T *>(raw);
        std::size_t built = 0;
        try {
            for (; built < n; ++built) {
                new (p + built) T();
            }
        } catch (...) {
            destroy_n(p, built);
            ::operator delete[](raw, std::align_val_t{alignof(T)});
            throw;
        }
        return p;
    }

    void release() {
        if (data_ != nullptr) {
            const std::size_t n = rows_ * cols_;
            destroy_n(data_, n);
            ::operator delete[](static_cast<void *>(data_), std::align_val_t{alignof(T)});
            data_ = nullptr;
        }
        rows_ = 0;
        cols_ = 0;
    }

public:
    Matrix() = default;

    Matrix(std::size_t rows, std::size_t cols) : rows_(rows), cols_(cols) {
        data_ = allocate_construct(rows_ * cols_);
    }

    ~Matrix() {
        release();
    }

    Matrix(const Matrix &other) : rows_(other.rows_), cols_(other.cols_) {
        if (rows_ == 0 || cols_ == 0) {
            return;
        }
        data_ = allocate_construct(rows_ * cols_);
        std::copy(other.data_, other.data_ + other.rows_ * other.cols_, data_);
    }

    Matrix &operator=(const Matrix &other) {
        if (this == &other) {
            return *this;
        }
        Matrix tmp(other);
        swap(tmp);
        return *this;
    }

    Matrix(Matrix &&other) noexcept
        : data_(other.data_), rows_(other.rows_), cols_(other.cols_) {
        other.data_ = nullptr;
        other.rows_ = 0;
        other.cols_ = 0;
    }

    Matrix &operator=(Matrix &&other) noexcept {
        if (this == &other) {
            return *this;
        }
        release();
        data_ = other.data_;
        rows_ = other.rows_;
        cols_ = other.cols_;
        other.data_ = nullptr;
        other.rows_ = 0;
        other.cols_ = 0;
        return *this;
    }

    void swap(Matrix &other) noexcept {
        using std::swap;
        swap(data_, other.data_);
        swap(rows_, other.rows_);
        swap(cols_, other.cols_);
    }

    [[nodiscard]] std::size_t rows() const {
        return rows_;
    }

    [[nodiscard]] std::size_t cols() const {
        return cols_;
    }

    [[nodiscard]] std::size_t linear_size() const {
        return rows_ * cols_;
    }

    /** Сырой указатель (row-major); nullptr если empty(). */
    [[nodiscard]] T *data() {
        return data_;
    }

    [[nodiscard]] const T *data() const {
        return data_;
    }

    [[nodiscard]] T &operator()(std::size_t row, std::size_t col) {
        return data_[row * cols_ + col];
    }

    [[nodiscard]] const T &operator()(std::size_t row, std::size_t col) const {
        return data_[row * cols_ + col];
    }

    /** Перевыделяет матрицу; старое содержимое теряется. */
    void resize(std::size_t rows, std::size_t cols) {
        Matrix tmp(rows, cols);
        swap(tmp);
    }

    void fill(const T &value) {
        std::fill_n(data_, linear_size(), value);
    }

    /**
     * Устанавливает размер (rows × cols) и заполняет value.
     * Если размер совпадает с текущим и буфер уже выделен — только fill (без realloc).
     */
    void assign_shape_fill(std::size_t rows, std::size_t cols, const T &value) {
        if (rows_ == rows && cols_ == cols && data_ != nullptr) {
            fill(value);
            return;
        }
        resize(rows, cols);
        fill(value);
    }
};

} // namespace straple
