#pragma once
class ReturnDataFusion
{
public:
    virtual ~ReturnDataFusion() {};
    virtual bool is_leagal() const = 0;
    virtual void release() = 0;
    virtual void clean_before_restock() = 0;
};
