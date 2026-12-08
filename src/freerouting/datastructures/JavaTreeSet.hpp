#pragma once
// C++ only: an insertion-only copy of java.util.TreeSet (TreeMap red-black tree).
//
// std::set gives the same result as a Java TreeSet only for a consistent total order. Some Java
// comparators of the port are not transitive (distance tolerances); with those the elements kept
// and their order depend on the exact tree shape and comparison sequence. This class reproduces
// TreeMap.put and TreeMap.fixAfterInsertion step by step, so the result is identical to Java.

#include <functional>
#include <memory>
#include <vector>

namespace freerouting::datastructures {

/// compare(a, b) returns negative, zero or positive like Java Comparator.compare.
template <class T>
class JavaTreeSet {
 public:
  using Compare = std::function<int(const T&, const T&)>;

  explicit JavaTreeSet(Compare compare) : compare_(std::move(compare)) {}

  /// Java TreeSet.add: false if an element comparing equal is already contained.
  bool add(T key) {
    Node* t = root_;
    if (t == nullptr) {
      compare_(key, key);  // Java type (and null) check
      root_ = newNode(std::move(key), nullptr);
      size_ = 1;
      return true;
    }
    int cmp = 0;
    Node* parent = nullptr;
    do {
      parent = t;
      cmp = compare_(key, t->key);
      if (cmp < 0) {
        t = t->left;
      } else if (cmp > 0) {
        t = t->right;
      } else {
        return false;
      }
    } while (t != nullptr);
    Node* e = newNode(std::move(key), parent);
    if (cmp < 0) {
      parent->left = e;
    } else {
      parent->right = e;
    }
    fixAfterInsertion(e);
    ++size_;
    return true;
  }

  int size() const { return size_; }
  bool empty() const { return size_ == 0; }

  /// The elements in ascending order.
  std::vector<T> toVector() const {
    std::vector<T> result;
    result.reserve(static_cast<size_t>(size_));
    std::vector<const Node*> stack;
    const Node* current = root_;
    while (current != nullptr || !stack.empty()) {
      while (current != nullptr) {
        stack.push_back(current);
        current = current->left;
      }
      current = stack.back();
      stack.pop_back();
      result.push_back(current->key);
      current = current->right;
    }
    return result;
  }

 private:
  static constexpr bool RED = false;
  static constexpr bool BLACK = true;

  struct Node {
    T key;
    Node* left = nullptr;
    Node* right = nullptr;
    Node* parent = nullptr;
    bool color = BLACK;
  };

  Node* newNode(T key, Node* parent) {
    nodes_.push_back(std::make_unique<Node>());
    Node* node = nodes_.back().get();
    node->key = std::move(key);
    node->parent = parent;
    return node;
  }

  static bool colorOf(const Node* p) { return p == nullptr ? BLACK : p->color; }
  static Node* parentOf(const Node* p) { return p == nullptr ? nullptr : p->parent; }
  static void setColor(Node* p, bool c) {
    if (p != nullptr) p->color = c;
  }
  static Node* leftOf(const Node* p) { return p == nullptr ? nullptr : p->left; }
  static Node* rightOf(const Node* p) { return p == nullptr ? nullptr : p->right; }

  void rotateLeft(Node* p) {
    if (p == nullptr) return;
    Node* r = p->right;
    p->right = r->left;
    if (r->left != nullptr) r->left->parent = p;
    r->parent = p->parent;
    if (p->parent == nullptr) {
      root_ = r;
    } else if (p->parent->left == p) {
      p->parent->left = r;
    } else {
      p->parent->right = r;
    }
    r->left = p;
    p->parent = r;
  }

  void rotateRight(Node* p) {
    if (p == nullptr) return;
    Node* l = p->left;
    p->left = l->right;
    if (l->right != nullptr) l->right->parent = p;
    l->parent = p->parent;
    if (p->parent == nullptr) {
      root_ = l;
    } else if (p->parent->right == p) {
      p->parent->right = l;
    } else {
      p->parent->left = l;
    }
    l->right = p;
    p->parent = l;
  }

  void fixAfterInsertion(Node* x) {
    x->color = RED;
    while (x != nullptr && x != root_ && x->parent->color == RED) {
      if (parentOf(x) == leftOf(parentOf(parentOf(x)))) {
        Node* y = rightOf(parentOf(parentOf(x)));
        if (colorOf(y) == RED) {
          setColor(parentOf(x), BLACK);
          setColor(y, BLACK);
          setColor(parentOf(parentOf(x)), RED);
          x = parentOf(parentOf(x));
        } else {
          if (x == rightOf(parentOf(x))) {
            x = parentOf(x);
            rotateLeft(x);
          }
          setColor(parentOf(x), BLACK);
          setColor(parentOf(parentOf(x)), RED);
          rotateRight(parentOf(parentOf(x)));
        }
      } else {
        Node* y = leftOf(parentOf(parentOf(x)));
        if (colorOf(y) == RED) {
          setColor(parentOf(x), BLACK);
          setColor(y, BLACK);
          setColor(parentOf(parentOf(x)), RED);
          x = parentOf(parentOf(x));
        } else {
          if (x == leftOf(parentOf(x))) {
            x = parentOf(x);
            rotateRight(x);
          }
          setColor(parentOf(x), BLACK);
          setColor(parentOf(parentOf(x)), RED);
          rotateLeft(parentOf(parentOf(x)));
        }
      }
    }
    root_->color = BLACK;
  }

  Compare compare_;
  Node* root_ = nullptr;
  int size_ = 0;
  std::vector<std::unique_ptr<Node>> nodes_;
};

}  // namespace freerouting::datastructures
