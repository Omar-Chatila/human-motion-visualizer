#ifndef LCDFM_H
#define LCDFM_H

#include <ostream>
#include <unordered_set>
#include <vector>

struct Node {
    float value;
    Node *parent;
    Node *below;
    Node *diag;
    Node *right;

    explicit Node(const float p_val) : value(p_val), parent(nullptr), below(nullptr), diag(nullptr), right(nullptr) {
    }

    Node(const float p_val, Node *p_parent) : value(p_val), parent(p_parent), below(nullptr), diag(nullptr),
                                              right(nullptr) {
    }

    friend std::ostream &operator<<(std::ostream &os, const Node &node) {
        os << node.value;
        if (node.parent != nullptr)
            os << "P: " << node.parent->value;
        if (node.right != nullptr)
            os << "| R: " << node.right->value;
        if (node.below != nullptr)
            os << "| B: " << node.below->value;
        if (node.diag != nullptr)
            os << "| D: " << node.diag->value;

        return os;
    }

    static Node *LCA(Node *n1, Node *n2) {
        std::unordered_set<Node *> ancestors;

        while (n1 != nullptr) {
            ancestors.insert(n1);
            n1 = n1->parent;
        }

        while (n2 != nullptr) {
            if (ancestors.contains(n2)) {
                return n2;
            }
            n2 = n2->parent;
        }
        return nullptr;
    }

    static std::pair<float, float> getPathCost(const Node *c1, const Node *c2, const Node *lca) {
        float cost1 = 0;
        while (c1 != lca) {
            cost1 = std::max(cost1, c1->value);
            c1 = c1->parent;
        }
        float cost2 = 0;
        while (c2 != lca) {
            cost2 = std::max(cost2, c2->value);
            c2 = c2->parent;
        }
        return {cost1, cost2};
    }
};

class LCDFM {
public:
    LCDFM(float *p_G, int p_n, int p_m);

    ~LCDFM();

    std::pair<std::vector<int>, float> ComputeDiscreteLCFM();

private:
    float *G;
    const int n, m;
    Node **Nodes;

    [[nodiscard]] constexpr int I(const int i, const int j) const {
        return i * m + j;
    }

    void AddToTree(int i, int j, Node *toAdd) const;
};

#endif //LCDFM_H
