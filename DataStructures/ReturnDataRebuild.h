#pragma once
class ReturnDataRebuild
{
public:
    virtual ~ReturnDataRebuild() {};
    virtual bool is_leagal() const = 0;
    virtual void release() = 0;
    virtual void clean_before_restock() = 0;
};
