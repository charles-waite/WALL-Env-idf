#pragma once

#include <access/AccessControl.h>
#include <app/server/Server.h>

#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace FabricSharing {

enum class Action { Status, Enable, Disable };

inline bool ParseChange(const char *action, const char *index, Action &result, chip::FabricIndex &fabric)
{
    if (std::strcmp(action, "on") == 0) {
        result = Action::Enable;
    } else if (std::strcmp(action, "off") == 0) {
        result = Action::Disable;
    } else {
        return false;
    }

    if (*index < '0' || *index > '9') {
        return false;
    }
    char *end;
    const auto value = std::strtoul(index, &end, 10);
    if (*end != '\0' || value < chip::kMinValidFabricIndex || value > chip::kMaxValidFabricIndex) {
        return false;
    }
    fabric = static_cast<chip::FabricIndex>(value);
    return true;
}

inline CHIP_ERROR Matches(const chip::Access::AccessControl::Entry &entry, chip::EndpointId endpoint,
                          chip::ClusterId cluster, bool &matches)
{
    using namespace chip::Access;
    AuthMode auth;
    Privilege privilege;
    size_t subjects, targets;
    ReturnErrorOnFailure(entry.GetAuthMode(auth));
    ReturnErrorOnFailure(entry.GetPrivilege(privilege));
    ReturnErrorOnFailure(entry.GetSubjectCount(subjects));
    ReturnErrorOnFailure(entry.GetTargetCount(targets));
    matches = false;
    if (auth == AuthMode::kCase && privilege == Privilege::kView && subjects == 0 && targets == 1) {
        AccessControl::Entry::Target target;
        ReturnErrorOnFailure(entry.GetTarget(0, target));
        matches = target.flags == (AccessControl::Entry::Target::kEndpoint | AccessControl::Entry::Target::kCluster) &&
            target.endpoint == endpoint && target.cluster == cluster;
    }
    return CHIP_NO_ERROR;
}

// Call on the Matter thread. The ACL itself stores the opt-in state.
inline CHIP_ERROR Apply(Action action, chip::FabricIndex fabric, chip::EndpointId endpoint,
                        chip::ClusterId cluster, bool &enabled)
{
    using namespace chip::Access;
    constexpr auto flags = AccessControl::Entry::Target::kEndpoint | AccessControl::Entry::Target::kCluster;

    VerifyOrReturnError(endpoint != chip::kInvalidEndpointId, CHIP_ERROR_INCORRECT_STATE);
    VerifyOrReturnError(chip::Server::GetInstance().GetFabricTable().FindFabricWithIndex(fabric) != nullptr,
                        CHIP_ERROR_NOT_FOUND);

    auto &acl = GetAccessControl();
    size_t count;
    ReturnErrorOnFailure(acl.GetEntryCount(fabric, count));
    enabled = false;
    while (count > 0) {
        const size_t index = --count;
        {
            AccessControl::Entry entry;
            ReturnErrorOnFailure(acl.ReadEntry(fabric, index, entry));
            bool matches;
            ReturnErrorOnFailure(Matches(entry, endpoint, cluster, matches));
            if (!matches) {
                continue;
            }
        }

        if (action != Action::Disable) {
            enabled = true;
            return CHIP_NO_ERROR;
        }
        // Walk backwards so deleting this entry keeps earlier indices valid.
        ReturnErrorOnFailure(acl.DeleteEntry(nullptr, fabric, index));
    }

    if (action == Action::Enable) {
        AccessControl::Entry entry;
        AccessControl::Entry::Target target{};
        target.flags = flags;
        target.endpoint = endpoint;
        target.cluster = cluster;
        ReturnErrorOnFailure(acl.PrepareEntry(entry));
        ReturnErrorOnFailure(entry.SetFabricIndex(fabric));
        ReturnErrorOnFailure(entry.SetAuthMode(AuthMode::kCase));
        ReturnErrorOnFailure(entry.SetPrivilege(Privilege::kView));
        ReturnErrorOnFailure(entry.AddTarget(nullptr, target));
        ReturnErrorOnFailure(acl.CreateEntry(nullptr, fabric, nullptr, entry));
        enabled = true;
    }
    return CHIP_NO_ERROR;
}


struct ProfileRecord {
    static constexpr uint8_t Pending = 1;
    static constexpr uint8_t Managed = 2;
    static constexpr uint8_t Unmanaged = 3;
    uint8_t state = 0;
    uint8_t entryIndex = 0;
};

inline void ProfileKey(const char *prefix, chip::FabricIndex index, char (&key)[16])
{
    std::snprintf(key, sizeof(key), "%s/acl/%u", prefix, unsigned(index));
}

inline CHIP_ERROR LoadRecord(const char *prefix, const chip::FabricInfo &fabric, ProfileRecord &record)
{
    const auto identity = fabric.GetCompressedFabricId();
    char key[16];
    ProfileKey(prefix, fabric.GetFabricIndex(), key);
    auto &storage = chip::Server::GetInstance().GetPersistentStorage();
    uint8_t data[2 + sizeof(identity)]{};
    uint16_t size = sizeof(data);
    const auto error = storage.SyncGetKeyValue(key, data, size);
    if (error == CHIP_ERROR_PERSISTED_STORAGE_VALUE_NOT_FOUND) {
        return CHIP_NO_ERROR;
    }
    ReturnErrorOnFailure(error);
    if (size == sizeof(data) && std::memcmp(data + 1, &identity, sizeof(identity)) == 0) {
        record = { data[0], data[1 + sizeof(identity)] };
    } else if (size == sizeof(data) - 1 && std::memcmp(data + 1, &identity, sizeof(identity)) == 0) {
        // The earlier local build recorded ownership without an entry index.
        // Preserve the ACL when upgrading from that ambiguous record.
        record.state = ProfileRecord::Unmanaged;
    }
    return CHIP_NO_ERROR;
}

inline CHIP_ERROR SaveRecord(const char *prefix, const chip::FabricInfo &fabric, const ProfileRecord &record)
{
    const auto identity = fabric.GetCompressedFabricId();
    char key[16];
    ProfileKey(prefix, fabric.GetFabricIndex(), key);
    uint8_t data[2 + sizeof(identity)]{};
    data[0] = record.state;
    std::memcpy(data + 1, &identity, sizeof(identity));
    data[1 + sizeof(identity)] = record.entryIndex;
    return chip::Server::GetInstance().GetPersistentStorage().SyncSetKeyValue(key, data, sizeof(data));
}

inline CHIP_ERROR DeleteRecord(const char *prefix, chip::FabricIndex index)
{
    char key[16];
    ProfileKey(prefix, index, key);
    const auto error = chip::Server::GetInstance().GetPersistentStorage().SyncDeleteKeyValue(key);
    return error == CHIP_ERROR_PERSISTED_STORAGE_VALUE_NOT_FOUND ? CHIP_NO_ERROR : error;
}

class Profile : public chip::FabricTable::Delegate, public chip::Access::AccessControl::EntryListener {
public:
    using ErrorHandler = void (*)(chip::FabricIndex, CHIP_ERROR);

    Profile(chip::ClusterId cluster, const char *keyPrefix) : mCluster(cluster), mKeyPrefix(keyPrefix) {}

    CHIP_ERROR Start(chip::EndpointId endpoint, bool automaticSharing, ErrorHandler handler)
    {
        mEndpoint = endpoint;
        mAutomaticSharing = automaticSharing;
        mErrorHandler = handler;

        auto &fabrics = chip::Server::GetInstance().GetFabricTable();
        ReturnErrorOnFailure(fabrics.AddFabricDelegate(this));
        if (mAutomaticSharing) {
            chip::Access::GetAccessControl().AddEntryListener(*this);
        }
        return CHIP_NO_ERROR;
    }

    void ReconcileExistingFabrics()
    {
        for (const auto &fabric : chip::Server::GetInstance().GetFabricTable()) {
            Reconcile(fabric);
        }
    }

    void OnFabricCommitted(const chip::FabricTable &fabrics, chip::FabricIndex index) override
    {
        if (mAutomaticSharing) {
            if (const auto *fabric = fabrics.FindFabricWithIndex(index)) {
                Reconcile(*fabric);
            }
        }
    }

    void OnFabricRemoved(const chip::FabricTable &, chip::FabricIndex index) override
    {
        const auto error = DeleteRecord(mKeyPrefix, index);
        if (error != CHIP_NO_ERROR) {
            mErrorHandler(index, error);
        }
    }

    void OnEntryChanged(const chip::Access::SubjectDescriptor *, chip::FabricIndex index, size_t entryIndex,
                        const chip::Access::AccessControl::Entry *entry, ChangeType change) override
    {
        const auto *fabric = chip::Server::GetInstance().GetFabricTable().FindFabricWithIndex(index);
        if (fabric != nullptr && change != ChangeType::kAdded) {
            const auto error = TrackChange(*fabric, entryIndex, entry, change);
            if (error != CHIP_NO_ERROR) {
                mErrorHandler(index, error);
            }
        }
    }

private:
    CHIP_ERROR TrackChange(const chip::FabricInfo &fabric, size_t entryIndex,
                           const chip::Access::AccessControl::Entry *entry, ChangeType change)
    {
        ProfileRecord record;
        ReturnErrorOnFailure(LoadRecord(mKeyPrefix, fabric, record));
        if (record.state != ProfileRecord::Managed && record.state != ProfileRecord::Pending) {
            return CHIP_NO_ERROR;
        }
        if (change == ChangeType::kRemoved && entryIndex < record.entryIndex) {
            --record.entryIndex;
        } else if (entryIndex == record.entryIndex) {
            bool matches = false;
            if (change == ChangeType::kUpdated && entry != nullptr) {
                ReturnErrorOnFailure(Matches(*entry, mEndpoint, mCluster, matches));
            }
            if (matches) {
                return CHIP_NO_ERROR;
            }
            record.state = ProfileRecord::Unmanaged;
        } else {
            return CHIP_NO_ERROR;
        }
        return SaveRecord(mKeyPrefix, fabric, record);
    }

    CHIP_ERROR ReconcileRecord(const chip::FabricInfo &fabric)
    {
        const auto index = fabric.GetFabricIndex();
        auto &acl = chip::Access::GetAccessControl();
        ProfileRecord record;
        ReturnErrorOnFailure(LoadRecord(mKeyPrefix, fabric, record));
        size_t count;
        ReturnErrorOnFailure(acl.GetEntryCount(index, count));
        if (record.state != 0) {
            bool matches = false;
            if ((record.state == ProfileRecord::Pending || record.state == ProfileRecord::Managed) &&
                record.entryIndex < count) {
                chip::Access::AccessControl::Entry entry;
                ReturnErrorOnFailure(acl.ReadEntry(index, record.entryIndex, entry));
                ReturnErrorOnFailure(Matches(entry, mEndpoint, mCluster, matches));
            }
            if (!mAutomaticSharing) {
                if (matches) {
                    ReturnErrorOnFailure(acl.DeleteEntry(nullptr, index, record.entryIndex));
                }
                return DeleteRecord(mKeyPrefix, index);
            }
            const auto state = matches ? ProfileRecord::Managed : ProfileRecord::Unmanaged;
            if (record.state != state) {
                record.state = state;
                return SaveRecord(mKeyPrefix, fabric, record);
            }
            return CHIP_NO_ERROR;
        }
        if (!mAutomaticSharing) {
            return CHIP_NO_ERROR;
        }

        bool enabled;
        ReturnErrorOnFailure(Apply(Action::Status, index, mEndpoint, mCluster, enabled));
        if (enabled) {
            // Leave a pre-existing grant under administrator control, including future revocation.
            record.state = ProfileRecord::Unmanaged;
            return SaveRecord(mKeyPrefix, fabric, record);
        }
        VerifyOrReturnError(count <= UINT8_MAX, CHIP_ERROR_NO_MEMORY);
        // New entries append to the fabric's ACL. Journal the index before creating the grant.
        record = { ProfileRecord::Pending, static_cast<uint8_t>(count) };
        ReturnErrorOnFailure(SaveRecord(mKeyPrefix, fabric, record));
        const auto error = Apply(Action::Enable, index, mEndpoint, mCluster, enabled);
        if (error != CHIP_NO_ERROR) {
            ReturnErrorOnFailure(DeleteRecord(mKeyPrefix, index));
            return error;
        }
        record.state = ProfileRecord::Managed;
        return SaveRecord(mKeyPrefix, fabric, record);
    }

    void Reconcile(const chip::FabricInfo &fabric)
    {
        const auto error = ReconcileRecord(fabric);
        if (error != CHIP_NO_ERROR) {
            mErrorHandler(fabric.GetFabricIndex(), error);
        }
    }

    const chip::ClusterId mCluster;
    const char *const mKeyPrefix;
    chip::EndpointId mEndpoint = chip::kInvalidEndpointId;
    bool mAutomaticSharing = false;
    ErrorHandler mErrorHandler = nullptr;
};

} // namespace FabricSharing
