#pragma once

#include <cstddef>
#include <memory>
#include <optional>
#include <stdexcept>
#include <typeindex>
#include <unordered_map>
#include <utility>
#include <vector>

namespace space_command::detail {

class ComponentPools {
public:
    void resize(std::size_t size) {
        for (auto& entry : pools_) {
            entry.second->resize(size);
        }
        size_ = size;
    }

    void erase(std::size_t index) noexcept {
        for (auto& entry : pools_) {
            entry.second->erase(index);
        }
    }

    template <typename Component>
    Component& add(std::size_t index, Component component) {
        auto& storage = get_or_create<Component>();
        if (index >= storage.values.size()) {
            throw std::out_of_range("Component storage index is out of range.");
        }
        if (storage.get(index) != nullptr) {
            throw std::logic_error("Entity already has this component.");
        }
        return storage.insert(index, std::move(component));
    }

    template <typename Component>
    [[nodiscard]] Component* get(std::size_t index) noexcept {
        auto* storage = find<Component>();
        return storage == nullptr ? nullptr : storage->get(index);
    }

    template <typename Component>
    [[nodiscard]] const Component* get(std::size_t index) const noexcept {
        const auto* storage = find<Component>();
        return storage == nullptr ? nullptr : storage->get(index);
    }

    template <typename Component>
    bool remove(std::size_t index) noexcept {
        auto* storage = find<Component>();
        if (storage == nullptr || storage->get(index) == nullptr) {
            return false;
        }
        storage->erase(index);
        return true;
    }

private:
    struct PoolBase {
        virtual ~PoolBase() = default;
        virtual void resize(std::size_t size) = 0;
        virtual void erase(std::size_t index) noexcept = 0;
    };

    template <typename Component>
    struct Pool final : PoolBase {
        explicit Pool(std::size_t size) : values(size) {}

        void resize(std::size_t size) override {
            values.resize(size);
        }

        void erase(std::size_t index) noexcept override {
            if (index < values.size()) {
                values[index].reset();
            }
        }

        [[nodiscard]] Component* get(std::size_t index) noexcept {
            if (index >= values.size() || !values[index]) {
                return nullptr;
            }
            return &*values[index];
        }

        [[nodiscard]] const Component* get(std::size_t index) const noexcept {
            if (index >= values.size() || !values[index]) {
                return nullptr;
            }
            return &*values[index];
        }

        Component& insert(std::size_t index, Component component) {
            values[index].emplace(std::move(component));
            return *values[index];
        }

        std::vector<std::optional<Component>> values;
    };

    template <typename Component>
    Pool<Component>& get_or_create() {
        const std::type_index key{typeid(Component)};
        const auto existing = pools_.find(key);
        if (existing != pools_.end()) {
            return *static_cast<Pool<Component>*>(existing->second.get());
        }

        auto pool = std::make_unique<Pool<Component>>(size_);
        auto* pool_pointer = pool.get();
        pools_.emplace(key, std::move(pool));
        return *pool_pointer;
    }

    template <typename Component>
    Pool<Component>* find() noexcept {
        const auto existing = pools_.find(std::type_index{typeid(Component)});
        return existing == pools_.end()
                   ? nullptr
                   : static_cast<Pool<Component>*>(existing->second.get());
    }

    template <typename Component>
    const Pool<Component>* find() const noexcept {
        const auto existing = pools_.find(std::type_index{typeid(Component)});
        return existing == pools_.end()
                   ? nullptr
                   : static_cast<const Pool<Component>*>(existing->second.get());
    }

    std::size_t size_{0};
    std::unordered_map<std::type_index, std::unique_ptr<PoolBase>> pools_;
};

} // namespace space_command::detail
