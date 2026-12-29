/*
 * OpenVINS: An Open Platform for Visual-Inertial Research
 * Copyright (C) 2018-2023 Patrick Geneva
 * Copyright (C) 2018-2023 Guoquan Huang
 * Copyright (C) 2018-2023 OpenVINS Contributors
 * Copyright (C) 2018-2019 Kevin Eckenhoff
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 *
 * Modified for Xingji VIO, 2026-12-29. See NOTICE.md for provenance.
 */

#pragma once

#include "xingji/model/state_block.hpp"

namespace xingji::model {

/**
 * @brief Derived Type class that implements vector variables
 */
class VectorBlock : public StateBlock {

public:
    /**
   * @brief Default constructor for Vec
   * @param dim Size of the vector (will be same as error state)
   */
    VectorBlock(int dim) : StateBlock(dim) {
        _value = Eigen::VectorXd::Zero(dim);
        _fej = Eigen::VectorXd::Zero(dim);
    }

    ~VectorBlock() {}

    /**
   * @brief Implements the update operation through standard vector addition
   *
   * \f{align*}{
   * \mathbf{v} &= \hat{\mathbf{v}} + \tilde{\mathbf{v}}_{dx}
   * \f}
   *
   * @param dx Additive error state correction
   */
    void update(const Eigen::VectorXd& dx) override {
        assert(dx.rows() == _size);
        set_value(_value + dx);
    }

    /**
   * @brief Performs all the cloning
   */
    std::shared_ptr<StateBlock> clone() override {
        auto Clone = std::shared_ptr<StateBlock>(new VectorBlock(_size));
        Clone->set_value(value());
        Clone->set_fej(fej());
        return Clone;
    }
};

} // namespace xingji::model
